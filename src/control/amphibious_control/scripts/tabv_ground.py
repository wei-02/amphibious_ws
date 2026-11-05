#!/usr/bin/env python3
import json
import math
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import TwistStamped, PoseStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse

from amphibious_control.ground_ros import GroundFeedback
from amphibious_control.tabv_ground_core import validate_ground_path, follow_ground_path, ground_plan_usable
from amphibious_tabv.ground_support import GroundSupport
from amphibious_tabv.preview_core import rotate


class TabvGround:
    def __init__(self):
        if not rospy.get_param('~simulation_only', False) or not rospy.get_param('/use_sim_time', False):
            raise RuntimeError('TABV ground executor is restricted to explicit simulation')
        self.lock = threading.RLock()
        self.inputs = {}
        self.goal = self.path = None
        self.goal_stamp = None
        self.path_received_wall = 0.0
        self.state, self.reason = 'IDLE', 'Select a ground goal after ready=true'
        self.arrival = None
        self.started = 0.0
        self.support = GroundSupport(-.1652)
        self.obstacles = set()
        self.feedback = GroundFeedback('/iris_0/mavros', False)
        self.command = rospy.Publisher('/ground/cmd_vel_auto', TwistStamped, queue_size=1)
        self.permission = rospy.Publisher('/ground/auto_enabled', Bool, queue_size=1)
        self.ready_pub = rospy.Publisher('/tabv_ground/ready', Bool, queue_size=1)
        self.status_pub = rospy.Publisher('/tabv_ground/status', String, queue_size=1, latch=True)
        self.subscribers = [
            rospy.Subscriber('/tabv/odom', Odometry, self.receive, callback_args='odom', queue_size=1),
            rospy.Subscriber('/hybrid/ground_allowed', Bool, self.receive, callback_args='allowed', queue_size=1),
            rospy.Subscriber('/tabv/status', String, self.receive, callback_args='planner', queue_size=1),
            rospy.Subscriber('/tabv/ground_support', OccupancyGrid, self.ground_map, queue_size=1),
            rospy.Subscriber('/tabv/map/occupancy_inflate', PointCloud2, self.obstacle_map, queue_size=1, buff_size=4194304),
            rospy.Subscriber('/tabv/requested_goal', PoseStamped, self.new_goal, queue_size=1),
            rospy.Subscriber('/tabv/ground_trajectory', Path, self.new_path, queue_size=1),
            rospy.Subscriber('/ground/cmd_vel_manual', TwistStamped, self.manual, queue_size=1)]
        rospy.Service('/tabv_ground/cancel', Trigger, self.cancel)
        rospy.on_shutdown(self.stop)

    def receive(self, message, name):
        with self.lock:
            self.inputs[name] = (message, time.monotonic())

    def fresh(self, name, maximum=.8):
        if name not in self.inputs or time.monotonic() - self.inputs[name][1] > maximum:
            return False
        message = self.inputs[name][0]
        return not hasattr(message, 'header') or -.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < maximum

    def ground_map(self, message):
        if (message.header.frame_id != 'tabv_map' or message.info.width != message.info.height
                or message.info.width != 80 or abs(message.info.resolution - .2) > 1e-5
                or len(message.data) != 6400 or abs(message.info.origin.position.x + 8) > 1e-5
                or abs(message.info.origin.position.y + 8) > 1e-5):
            return
        with self.lock:
            self.support.data = list(message.data)
            self.inputs['support'] = (message, time.monotonic())

    def obstacle_map(self, message):
        if message.header.frame_id != 'tabv_map':
            return
        if time.monotonic() - getattr(self, 'last_obstacle_wall', 0.0) < .2:
            return
        self.last_obstacle_wall = time.monotonic()
        fields = {field.name: field for field in message.fields}
        if not all(name in fields and fields[name].datatype == PointField.FLOAT32 for name in ('x', 'y', 'z')):
            return
        try:
            dtype = np.dtype(dict(names=['x', 'y', 'z'], formats=[('>' if message.is_bigendian else '<') + 'f4'] * 3,
                                  offsets=[fields[name].offset for name in ('x', 'y', 'z')], itemsize=message.point_step))
            cloud = np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                               strides=(message.row_step, message.point_step))
            selected = cloud[(cloud['z'] >= -.14) & (cloud['z'] <= .35)]
            coordinates = np.column_stack((selected['x'], selected['y']))
            coordinates = coordinates[np.isfinite(coordinates).all(axis=1)]
            cells = np.unique(np.floor(coordinates / .15).astype(np.int32), axis=0)
            obstacles = set(map(tuple, cells))
        except (ValueError, TypeError):
            return
        with self.lock:
            self.obstacles = obstacles
            self.inputs['obstacles'] = (time.monotonic(), time.monotonic())

    def healthy(self):
        feedback = self.feedback.snapshot(time.monotonic())
        planner_ready = self.fresh('planner', 1.5) and json.loads(self.inputs['planner'][0].data).get('input_ready', False)
        return (planner_ready and all(self.fresh(name) for name in ('odom', 'support', 'allowed'))
                and self.fresh('planner', 1.5) and self.fresh('obstacles', 1.5)
                and self.inputs['allowed'][0].data and feedback['fresh']
                and feedback['grounded'] and not feedback['armed'])

    def new_goal(self, message):
        with self.lock:
            if message.header.frame_id != 'tabv_map' or abs(message.pose.position.z) > .04 or not self.healthy():
                return
            self.goal = (message.pose.position.x, message.pose.position.y)
            self.goal_stamp = message.header.stamp.to_sec()
            self.path, self.arrival = None, None
            self.started = time.monotonic()
            self.state, self.reason = 'WAIT_PLAN', 'New TABV goal; old trajectory discarded'

    def new_path(self, message):
        with self.lock:
            if not message.poses:
                self.path = None
                return
            if self.goal is None or message.header.frame_id != 'tabv_map':
                return
            stamp = message.header.stamp.to_sec()
            if stamp < self.goal_stamp or not -.05 <= rospy.Time.now().to_sec() - stamp < 1.0:
                return
            try:
                points = [(pose.pose.position.x, pose.pose.position.y, pose.pose.position.z) for pose in message.poses]
                self.path = validate_ground_path(points)
                self.path_received_wall = time.monotonic()
                self.state, self.reason = 'TRACKING', 'Following validated TABV ground trajectory'
            except ValueError as error:
                self.path = None
                self.reason = str(error)

    def cancel(self, request):
        with self.lock:
            self.goal = self.path = None
            self.state, self.reason = 'CANCELED', 'Explicit cancel; select a new target'
            self.stop()
        return TriggerResponse(True, self.reason)

    def manual(self, message):
        if message.header.frame_id == 'base_link' and -.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < .3:
            self.cancel(None)

    def clear(self, first, second):
        count = max(1, math.ceil(math.dist(first, second) / .05))
        for index in range(count + 1):
            point = [first[axis] + (second[axis] - first[axis]) * index / count for axis in range(2)]
            if not self.support.traversable(point, .3):
                return False
            cell = (math.floor(point[0] / .15), math.floor(point[1] / .15))
            if any((cell[0] + dx, cell[1] + dy) in self.obstacles for dx in (-1, 0, 1) for dy in (-1, 0, 1)):
                return False
        return True

    def stop(self):
        message = TwistStamped()
        message.header.stamp, message.header.frame_id = rospy.Time.now(), 'base_link'
        self.command.publish(message)
        self.permission.publish(Bool(data=False))

    def tick(self):
        ready = self.healthy()
        self.ready_pub.publish(Bool(data=ready))
        linear = angular = 0.0
        active = False
        if self.goal is not None:
            feedback = self.feedback.snapshot(time.monotonic())
            if (time.monotonic() - self.started > 180 or feedback['armed']
                    or self.fresh('allowed') and not self.inputs['allowed'][0].data):
                self.goal = self.path = None
                self.state, self.reason = 'FAULT', 'Authority lost or task timeout; select a new target'
            elif not ready:
                self.path = None
                self.state, self.reason = 'WAIT_INPUT', 'Stopped until fresh localization, map, and mode feedback return'
            else:
                planner = json.loads(self.inputs['planner'][0].data)
                odom = self.inputs['odom'][0]
                position = (odom.pose.pose.position.x, odom.pose.pose.position.y)
                quaternion = odom.pose.pose.orientation
                forward = rotate([1, 0, 0], [quaternion.x, quaternion.y, quaternion.z, quaternion.w])
                yaw = math.atan2(forward[1], forward[0])
                if math.dist(position, self.goal) < .15:
                    if self.feedback.snapshot(time.monotonic())['stationary']:
                        self.arrival = self.arrival or time.monotonic()
                        if time.monotonic() - self.arrival > .8:
                            self.goal = self.path = None
                            self.state, self.reason = 'SUCCEEDED', 'Ground target reached and stopped'
                    else:
                        self.arrival = None
                elif self.path and ground_plan_usable(planner, time.monotonic() - self.path_received_wall):
                    try:
                        linear, angular = follow_ground_path(position, yaw, self.path, self.clear)
                        active = True
                        self.state, self.reason = 'TRACKING', ('Rechecking last safe path during transient replan failure' if planner.get('planner_state') == 'NO_PATH' else 'Following validated TABV ground trajectory')
                    except ValueError as error:
                        self.state, self.reason = 'WAIT_PLAN', str(error)
                else:
                    self.path = None
                    self.state, self.reason = 'WAIT_PLAN', 'Stopped: TABV ' + planner.get('planner_state', 'unavailable')
        message = TwistStamped()
        message.header.stamp, message.header.frame_id = rospy.Time.now(), 'base_link'
        message.twist.linear.x, message.twist.angular.z = (linear, angular) if active else (0.0, 0.0)
        self.command.publish(message)
        self.permission.publish(Bool(data=active))
        self.status_pub.publish(String(data=json.dumps(dict(state=self.state, reason=self.reason, goal=self.goal, ready=ready, input_age={name: round(time.monotonic() - value[1], 3) for name, value in self.inputs.items()}))))

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                self.tick()
            time.sleep(.05)


if __name__ == '__main__':
    rospy.init_node('tabv_ground')
    TabvGround().run()
