#!/usr/bin/env python3
import json
import math
import threading
import time
from collections import deque

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse

from amphibious_control.ground_ros import GroundFeedback
from amphibious_control.mission_core import SegmentRunner
from amphibious_control.tabv_mission_core import validate_tabv_mission, transition_complete, stationary_pose_window, air_replan_retry_available, shared_sim_pose_close
from amphibious_tabv.cloud_array import xyz_array
from amphibious_tabv.ground_support import GroundSupport


class FixedTabvMission:
    def __init__(self):
        if not rospy.get_param('~simulation_only', False) or not rospy.get_param('/use_sim_time', False):
            raise RuntimeError('Fixed TABV air/ground mission is simulation-only')
        if rospy.get_param('/tabv_sim_localization/pose_source', '') != 'gazebo_sim':
            raise RuntimeError('Both modes must use the explicit shared Gazebo truth source')
        self.lock = threading.RLock()
        self.height = float(rospy.get_param('~takeoff_height', 1.1))
        with open(rospy.get_param('~mission_file'), encoding='utf-8') as source:
            self.runner = SegmentRunner(validate_tabv_mission(yaml.safe_load(source), self.height))
        self.inputs = {}
        self.px4_history = deque(maxlen=300)
        self.support = GroundSupport(0)
        self.obstacles = np.empty((0, 3))
        self.feedback = GroundFeedback('/iris_0/mavros', True)
        self.worker = self.cleanup_worker = None
        self.service_result = None
        self.issued = None
        self.goal_acked = False
        self.air_retries = 0
        self.shared_since = None
        self.goal_stamp = 0.0
        self.last_goal_wall = 0.0
        self.near_since = None
        self.last_clock = rospy.Time.now().to_sec()
        self.clock_wall = time.monotonic()
        self.active = rospy.Publisher('/mission/active', Bool, queue_size=1)
        self.status = rospy.Publisher('/tabv_mission/status', String, queue_size=1, latch=True)
        self.ground_goal = rospy.Publisher('/tabv/goal_command', PoseStamped, queue_size=1)
        self.air_goal = rospy.Publisher('/tabv_air/goal_command', PoseStamped, queue_size=1)
        self.subscribers = [rospy.Subscriber(topic, kind, self.receive, callback_args=name, queue_size=1)
                            for name, topic, kind in (
                                ('local', '/iris_0/mavros/local_position/pose', PoseStamped),
                                ('hybrid', '/hybrid/status', String), ('flight', '/flight/status', String),
                                ('flight_ready', '/flight/ready', Bool), ('ground', '/tabv_ground/status', String),
                                ('ground_ready', '/tabv_ground/ready', Bool), ('odom', '/tabv/odom', Odometry),
                                ('air_odom', '/tabv_air/odom', Odometry), ('planner', '/tabv/status', String),
                                ('air_planner', '/tabv_air/status', String))]
        self.subscribers.extend([
            rospy.Subscriber('/tabv/ground_support', OccupancyGrid, self.ground_map, queue_size=1),
            rospy.Subscriber('/tabv/map/occupancy_inflate', PointCloud2, self.obstacle_map, queue_size=1, buff_size=4194304),
            rospy.Subscriber('/tabv/requested_goal', PoseStamped, self.goal_feedback, callback_args='ground', queue_size=1),
            rospy.Subscriber('/tabv_air/requested_goal', PoseStamped, self.goal_feedback, callback_args='air', queue_size=1),
            rospy.Subscriber('/ground/cmd_vel_manual', TwistStamped, self.manual, queue_size=1)])
        self.services = [rospy.Service('/tabv_mission/start', Trigger, self.start),
                         rospy.Service('/tabv_mission/cancel', Trigger, self.cancel)]
        rospy.on_shutdown(self.shutdown)

    def receive(self, message, name):
        with self.lock:
            self.inputs[name] = (message, time.monotonic())
            if name == 'local':
                stamp = message.header.stamp.to_sec()
                if self.px4_history and stamp <= self.px4_history[-1][0]:
                    self.px4_history.clear()
                point = message.pose.position
                self.px4_history.append((stamp, [point.x, point.y, point.z]))

    def fresh(self, name, maximum=.8):
        if name not in self.inputs or not 0 <= time.monotonic() - self.inputs[name][1] < maximum:
            return False
        message = self.inputs[name][0]
        return not hasattr(message, 'header') or -.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < maximum

    def text(self, name):
        return self.inputs[name][0].data.split(':', 1)[0] if name in self.inputs else ''

    def data(self, name):
        return json.loads(self.inputs[name][0].data) if name in self.inputs else {}

    def ground_map(self, message):
        if (message.header.frame_id != 'tabv_map' or message.info.width != 80 or message.info.height != 80
                or abs(message.info.resolution - .2) > 1e-5 or len(message.data) != 6400
                or abs(message.info.origin.position.x + 8) > 1e-5 or abs(message.info.origin.position.y + 8) > 1e-5):
            return
        with self.lock:
            self.support.data = list(message.data)
            self.inputs['support'] = (message, time.monotonic())

    def obstacle_map(self, message):
        if message.header.frame_id != 'tabv_map':
            return
        try:
            points = xyz_array(message)
        except (ValueError, TypeError):
            return
        with self.lock:
            self.obstacles = points
            self.inputs['obstacles'] = (message, time.monotonic())

    def column_clear(self, point):
        if not self.fresh('support') or not self.fresh('obstacles', 1.5) or not self.support.traversable(point[:2], .35):
            return False
        points = self.obstacles
        blocked = ((np.linalg.norm(points[:, :2] - np.asarray(point[:2]), axis=1) <= .35)
                   & (points[:, 2] >= -.1) & (points[:, 2] <= self.height + .3))
        return not np.any(blocked)

    def goal_feedback(self, message, kind):
        with self.lock:
            if self.runner.state != 'RUNNING' or message.header.stamp.to_sec() < self.goal_stamp:
                return
            current = self.runner.current
            target = current['target']
            actual = [message.pose.position.x, message.pose.position.y]
            if kind == 'air':
                actual.append(message.pose.position.z)
            if current['type'] != kind or target is None or math.dist(actual, target) > .001:
                self.halt('Another target publisher interrupted the fixed mission')
            else:
                self.goal_acked = True

    def start(self, request):
        with self.lock:
            if any(worker is not None and worker.is_alive() for worker in (self.worker, self.cleanup_worker)):
                return TriggerResponse(False, 'Previous service/cleanup still pending')
            observation = self.feedback.snapshot(time.monotonic())
            if (self.runner.state == 'RUNNING' or not observation['fresh'] or observation['armed']
                    or not observation['grounded'] or not observation['stationary']
                    or not self.fresh('hybrid') or self.text('hybrid') != 'GROUND_IDLE'):
                return TriggerResponse(False, 'Explicit start requires fresh stationary disarmed GROUND_IDLE')
            if not self.fresh('odom') or not self.fresh('air_odom') or not self.fresh('support'):
                return TriggerResponse(False, 'Shared localization and ground support are not ready')
            if self.data('ground').get('goal') is not None:
                return TriggerResponse(False, 'Cancel standalone ground target before starting mission')
            if not self.column_clear(self.runner.segments[0]['target']) or not self.column_clear(self.runner.segments[2]['target']):
                return TriggerResponse(False, 'Takeoff or landing footprint/vertical column is unknown or obstructed')
            self.shared_since = None
            self.runner.start(time.monotonic())
            self.issued = None
            self.service_result = None
            self.active.publish(Bool(data=True))
            return TriggerResponse(True, 'Accepted fixed ground/takeoff/air/land/ground task; no automatic retry on fault')

    def call(self, names, token):
        self.service_result = None
        def worker():
            success, reason = True, ''
            try:
                for name in names:
                    rospy.wait_for_service(name, timeout=5)
                    with self.lock:
                        if self.runner.state != 'RUNNING' or self.runner.token != token:
                            return
                    response = rospy.ServiceProxy(name, Trigger)()
                    if not response.success:
                        raise RuntimeError(name + ': ' + response.message)
            except Exception as error:
                success, reason = False, str(error)
            with self.lock:
                self.service_result = (token, success, reason)
        self.worker = threading.Thread(target=worker, daemon=True)
        self.worker.start()

    def publish_goal(self, target, kind):
        message = PoseStamped()
        message.header.stamp, message.header.frame_id = rospy.Time.now(), 'tabv_map'
        message.pose.position.x, message.pose.position.y = target[:2]
        message.pose.position.z = target[2] if kind == 'air' else 0.0
        message.pose.orientation.w = 1.0
        self.goal_stamp = message.header.stamp.to_sec()
        self.last_goal_wall = time.monotonic()
        (self.air_goal if kind == 'air' else self.ground_goal).publish(message)

    def halt(self, reason, canceled=False):
        self.runner.state = 'CANCELED' if canceled else 'FAULT'
        self.runner.reason = reason
        self.runner.token += 1
        self.active.publish(Bool(data=False))
        def cleanup():
            for name in ('/tabv_ground/cancel', '/flight/hold'):
                try:
                    rospy.wait_for_service(name, timeout=2)
                    rospy.ServiceProxy(name, Trigger)()
                except rospy.ROSException:
                    pass
                except rospy.ServiceException:
                    pass
        self.cleanup_worker = threading.Thread(target=cleanup, daemon=True)
        self.cleanup_worker.start()
        rospy.logwarn('Fixed TABV mission %s: %s', self.runner.state, reason)

    def cancel(self, request):
        with self.lock:
            self.halt('Explicit cancel; ground stopped, airborne controller holds; inspect then explicitly land', True)
            return TriggerResponse(True, self.runner.reason)

    def manual(self, message):
        if message.header.frame_id == 'base_link' and -.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < .3:
            with self.lock:
                if self.runner.state == 'RUNNING':
                    self.halt('Manual ground command interrupted mission', True)

    def execute(self):
        segment, token = self.runner.current, self.runner.token
        kind = segment['type']
        observation = self.feedback.snapshot(time.monotonic())
        grounded = observation['grounded'] and not observation['armed']
        if self.issued != token:
            self.goal_acked = False
            self.near_since = None
            if kind == 'ground':
                if not grounded or self.text('hybrid') != 'GROUND_IDLE' or not self.fresh('ground_ready') or not self.inputs['ground_ready'][0].data:
                    raise ValueError('Ground handover lacks disarmed idle authority and fresh executor readiness')
                self.publish_goal(segment['target'], kind)
            elif kind == 'takeoff':
                truth = self.inputs['odom'][0].pose.pose
                local = self.inputs['local'][0].pose if self.fresh('local') else None
                close = local is not None and shared_sim_pose_close(
                    [truth.position.x, truth.position.y, truth.position.z],
                    [local.position.x, local.position.y, local.position.z],
                    [truth.orientation.x, truth.orientation.y, truth.orientation.z, truth.orientation.w],
                    [local.orientation.x, local.orientation.y, local.orientation.z, local.orientation.w])
                self.shared_since = (self.shared_since or time.monotonic()) if close else None
                if self.shared_since is None or time.monotonic() - self.shared_since < 2.5:
                    self.runner.reason = 'Waiting for shared simulation/PX4 pose agreement (0.12 m, 5 deg, 2.5 s)'
                    return
                if not self.fresh('local') or not stationary_pose_window(self.px4_history, rospy.Time.now().to_sec()):
                    self.runner.reason = 'Waiting for stable PX4 stationary pose before takeoff request'
                    return
                self.runner.reason = 'Executing segment'
                point = self.inputs['odom'][0].pose.pose.position
                if not grounded or not observation['stationary'] or not self.column_clear([point.x, point.y]):
                    raise ValueError('Takeoff requires confirmed stop and clear supported vertical column')
                if not self.column_clear(self.runner.segments[2]['target']):
                    raise ValueError('Landing zone no longer supported or clear')
                self.call(('/tabv_ground/cancel', '/hybrid/takeoff'), token)
            elif kind == 'air':
                self.air_retries = 0
                if self.text('hybrid') != 'AIRBORNE' or not self.fresh('flight_ready') or not self.inputs['flight_ready'][0].data:
                    raise ValueError('Air controller not ready after confirmed takeoff')
                self.publish_goal(segment['target'], kind)
            else:
                point = self.inputs['odom'][0].pose.pose.position
                if not self.column_clear([point.x, point.y]):
                    raise ValueError('Actual landing footprint/column is unknown or obstructed; holding for inspection')
                self.call(('/hybrid/land',), token)
            self.issued = token
            return
        if self.service_result and self.service_result[0] == token and not self.service_result[1]:
            raise ValueError('Service rejected: ' + self.service_result[2])
        if kind in ('ground', 'air') and not self.goal_acked and time.monotonic() - self.last_goal_wall > 1.5:
            self.publish_goal(segment['target'], kind)
        ground_done, air_near = False, False
        if kind == 'ground':
            if not self.fresh('ground'):
                raise ValueError('Ground execution feedback stale')
            status = self.data('ground')
            if self.goal_acked and status.get('state') == 'FAULT':
                raise ValueError('Ground execution failed: ' + status.get('reason', ''))
            point = self.inputs['odom'][0].pose.pose.position
            ground_done = (self.goal_acked and status.get('state') == 'SUCCEEDED'
                           and math.dist([point.x, point.y], segment['target']) < .18)
        elif kind == 'air':
            odom = self.inputs['odom'][0]
            point, speed = odom.pose.pose.position, odom.twist.twist.linear
            near = (self.goal_acked and math.dist([point.x, point.y, point.z], segment['target']) < .12
                    and math.sqrt(speed.x * speed.x + speed.y * speed.y + speed.z * speed.z) < .15)
            self.near_since = (self.near_since or time.monotonic()) if near else None
            air_near = self.near_since is not None and time.monotonic() - self.near_since >= 1.0
            if not near and self.fresh('air_planner') and self.fresh('flight_ready') and self.inputs['flight_ready'][0].data:
                flight_status = self.inputs['flight'][0].data
                if air_replan_retry_available(self.data('air_planner'), flight_status,
                                              time.monotonic() - self.last_goal_wall, self.air_retries):
                    self.air_retries += 1
                    self.goal_acked = False
                    self.publish_goal(segment['target'], kind)
                    self.runner.reason = 'Fresh validated air plan recovered; reissued same target (%d/3)' % self.air_retries
                    rospy.logwarn(self.runner.reason)
                elif flight_status.startswith('HOLD: TABV planning unavailable:'):
                    self.runner.reason = 'Air planning interrupted; holding until a fresh valid plan recovers or segment times out'
            elif near:
                self.runner.reason = 'Air goal near; confirming speed and dwell before landing' 
        service_done = kind not in ('takeoff', 'land') or self.service_result is not None and self.service_result[:2] == (token, True)
        if service_done and transition_complete(kind, grounded, observation['stationary'], self.text('hybrid'), self.text('flight'),
                                                ground_done, air_near, self.fresh('flight_ready') and self.inputs['flight_ready'][0].data):
            self.runner.advance(time.monotonic(), token)
            self.service_result = None

    def tick(self):
        wall, clock = time.monotonic(), rospy.Time.now().to_sec()
        if clock != self.last_clock:
            self.clock_wall = wall
        if self.runner.state == 'RUNNING':
            try:
                if clock < self.last_clock or wall - self.clock_wall > .5:
                    raise ValueError('Simulation clock reset/stopped')
                if not all(self.fresh(name) for name in ('odom', 'air_odom', 'hybrid', 'flight')) or not self.feedback.snapshot(wall)['fresh']:
                    raise ValueError('Shared localization or mode feedback stale')
                if self.inputs['odom'][0].header.frame_id != 'tabv_map' or self.inputs['air_odom'][0].header.frame_id != 'tabv_map':
                    raise ValueError('Shared map frame changed')
                if self.text('hybrid') == 'FAULT' or self.text('flight') in ('FAULT', 'RELEASED'):
                    raise ValueError('Existing flight/mode safety protection triggered')
                if wall - self.runner.started > self.runner.current['timeout']:
                    raise ValueError('Segment timeout; no automatic retry')
                self.execute()
            except (ValueError, TypeError, KeyError) as error:
                self.halt(str(error))
        self.last_clock = clock
        self.active.publish(Bool(data=self.runner.state == 'RUNNING'))
        self.status.publish(String(data=json.dumps(dict(state=self.runner.state, index=self.runner.index,
                                                       segment=self.runner.current, reason=self.runner.reason, air_goal_retries=self.air_retries))))

    def shutdown(self):
        self.active.publish(Bool(data=False))

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                self.tick()
            time.sleep(.05)


if __name__ == '__main__':
    rospy.init_node('tabv_fixed_mission')
    FixedTabvMission().run()
