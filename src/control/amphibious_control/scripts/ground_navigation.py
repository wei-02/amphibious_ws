#!/usr/bin/env python3
import json
import math
import threading
import time

import rospy
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse

from amphibious_control.navigation_core import FlatGrid, GoalExplorer, SpatialProgress, track_path
from amphibious_control.flight_core import rotation


class GroundNavigation:
    def __init__(self):
        self.lock = threading.RLock()
        self.frame = rospy.get_param('~frame', 'camera_init')
        self.grid = FlatGrid(**{name: float(rospy.get_param('~' + name, default)) for name, default in (
            ('resolution', 0.15), ('size', 20.0), ('radius', 0.38), ('floor_z', -0.2652),
            ('floor_tolerance', 0.04), ('obstacle_min', 0.07), ('obstacle_max', 0.7), ('ttl', 30.0))})
        mounts = rospy.get_param('~mounts', '')
        if mounts:
            with open(mounts, encoding='utf-8') as handle:
                mount = yaml.safe_load(handle)['mid360']
            if any(abs(value) > 1e-6 for value in mount['rpy']):
                raise ValueError('Current ground navigation requires zero-rotation MID360 mount, as does the flight executor')
            self.offset = mount['xyz']
        else:
            self.offset = rospy.get_param('~sensor_offset', [0.0, 0.0, 0.1])
        if len(self.offset) != 3 or not all(math.isfinite(value) for value in self.offset):
            raise ValueError('Invalid sensor offset')
        self.inputs = {}
        self.known_start_radius = float(rospy.get_param('~known_start_radius', 0.0))
        if not 0 <= self.known_start_radius <= 1.0:
            raise ValueError('Known flat spawn prior must be 0..1 m')
        self.known_start = None
        self.goal = None
        self.requested_goal = None
        self.subgoal_kind, self.completion = 'IDLE', None
        self.explorer = GoalExplorer(self.grid)
        self.goal_limit = float(rospy.get_param('~goal_coordinate_limit', 200.0))
        self.navigation_timeout = float(rospy.get_param('~navigation_timeout', 1200.0))
        self.no_progress_timeout = float(rospy.get_param('~no_progress_timeout', 60.0))
        if not all(math.isfinite(value) and value > 0 for value in (self.goal_limit, self.navigation_timeout, self.no_progress_timeout)):
            raise ValueError('Invalid exploration envelope or timeout')
        self.progress = SpatialProgress(timeout=self.no_progress_timeout)
        self.goal_id = 0
        self.mission_owned = False
        self.state, self.reason = 'IDLE', 'Waiting for a ground goal'
        self.path, self.free = [], set()
        self.last_plan = self.last_grid = -float('inf')
        self.last_clock = rospy.Time.now().to_sec()
        self.last_clock_wall = time.monotonic()
        self.started = self.arrival = None
        self.command = rospy.Publisher('/ground/cmd_vel_auto', TwistStamped, queue_size=1)
        self.permission = rospy.Publisher('/ground/auto_enabled', Bool, queue_size=1)
        self.status = rospy.Publisher('/ground_nav/status', String, queue_size=1, latch=True)
        self.map_pub = rospy.Publisher('/ground_nav/map', OccupancyGrid, queue_size=1, latch=True)
        self.path_pub = rospy.Publisher('/ground_nav/path', Path, queue_size=1, latch=True)
        self.target_pub = rospy.Publisher('/ground_nav/requested_goal', PoseStamped, queue_size=1, latch=True)
        self.subscribers = [
            rospy.Subscriber('/Odometry', Odometry, self.receive, callback_args='odom', queue_size=1),
            rospy.Subscriber('/cloud_registered', PointCloud2, self.cloud, queue_size=1),
            rospy.Subscriber('/hybrid/status', String, self.receive, callback_args='hybrid', queue_size=1),
            rospy.Subscriber('/hybrid/ground_allowed', Bool, self.receive, callback_args='allowed', queue_size=1),
            rospy.Subscriber('/mission/active', Bool, self.receive, callback_args='mission', queue_size=1),
            rospy.Subscriber('/ground/cmd_vel_manual', TwistStamped, self.manual, queue_size=1),
            rospy.Subscriber('/ground_nav/goal', PoseStamped, self.goal_callback, callback_args=False, queue_size=1),
            rospy.Subscriber('/ground_nav/mission_goal', PoseStamped, self.goal_callback, callback_args=True, queue_size=1),
            rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.goal_callback, callback_args=False, queue_size=1),
        ]
        self.cancel_service = rospy.Service('/ground_nav/cancel', Trigger, self.cancel)
        rospy.on_shutdown(self.stop)

    def receive(self, message, name):
        with self.lock:
            self.inputs[name] = (message, time.monotonic())

    def fresh(self, name, age=0.5):
        entry = self.inputs.get(name)
        if entry is None or not 0 <= time.monotonic() - entry[1] < age:
            return False
        if hasattr(entry[0], 'header'):
            return -0.05 <= (rospy.Time.now() - entry[0].header.stamp).to_sec() < age
        return True

    def position(self):
        message = self.inputs['odom'][0]
        if message.header.frame_id != self.frame:
            raise ValueError('Odometry frame mismatch')
        pose = message.pose.pose
        quaternion = pose.orientation
        attitude = rotation([quaternion.x, quaternion.y, quaternion.z, quaternion.w])
        offset = attitude.dot(self.offset)
        point = (pose.position.x - offset[0], pose.position.y - offset[1])
        if not all(math.isfinite(value) for value in point) or math.acos(max(-1.0, min(1.0, attitude[2, 2]))) > math.radians(10):
            raise ValueError('Non-finite pose or excessive ground tilt')
        return point, math.atan2(attitude[1, 0], attitude[0, 0])

    def cloud(self, message):
        if message.header.frame_id != self.frame or not -0.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < 0.5:
            return
        try:
            points = list(point_cloud2.read_points(message, field_names=('x', 'y', 'z'), skip_nans=True))
        except (ValueError, AssertionError, KeyError) as error:
            rospy.logwarn_throttle(2, 'Invalid ground cloud: %s', error)
            return
        with self.lock:
            if not points:
                return
            self.grid.observe(points, message.header.stamp.to_sec())
            if self.known_start is None and self.known_start_radius and self.fresh('allowed') and self.inputs['allowed'][0].data and self.fresh('odom'):
                try:
                    self.known_start = self.position()[0]
                    rospy.logwarn('Using explicitly configured known FLAT spawn patch radius %.2f m; not sensor-inferred traversability', self.known_start_radius)
                except ValueError:
                    pass
            if self.known_start is not None:
                center = self.grid.cell(self.known_start)
                extent = int(math.ceil(self.known_start_radius / self.grid.resolution))
                for dx in range(-extent, extent + 1):
                    for dy in range(-extent, extent + 1):
                        cell = (center[0] + dx, center[1] + dy)
                        if self.grid.inside(cell) and math.dist(self.grid.center(cell), self.known_start) <= self.known_start_radius:
                            self.grid.support[cell] = message.header.stamp.to_sec()
            self.inputs['cloud'] = (message, time.monotonic())

    def transition(self, state, reason):
        self.state, self.reason = state, reason
        if state != 'ACTIVE':
            self.path = []
            self.publish_path()
            self.stop()

    def manual(self, message):
        if message.header.frame_id == 'base_link' and -0.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < 0.3:
            with self.lock:
                if self.goal is not None:
                    self.goal = None
                    self.transition('CANCELED', 'Manual input overrides navigation; submit a new goal')

    def goal_callback(self, message, mission_owned):
        with self.lock:
            if message.header.frame_id != self.frame or not -0.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < 1.0:
                rospy.logwarn('Ground goal rejected: frame=%s expected=%s age=%.3f', message.header.frame_id, self.frame, (rospy.Time.now() - message.header.stamp).to_sec())
                return
            point = (message.pose.position.x, message.pose.position.y)
            if not all(math.isfinite(value) and abs(value) <= self.goal_limit for value in point):
                rospy.logwarn('Ground goal rejected: invalid or beyond configured coordinate limit')
                return
            if not self.fresh('allowed') or not self.inputs['allowed'][0].data:
                rospy.logwarn('Ground goal rejected: ground authority unavailable')
                return
            if self.fresh('mission') and self.inputs['mission'][0].data and not mission_owned:
                rospy.logwarn('Ground goal rejected: active mission owns navigation; abort first')
                return
            self.goal, self.goal_id, self.mission_owned = point, message.header.stamp.to_nsec(), mission_owned
            self.started, self.arrival = time.monotonic(), None
            self.requested_goal, self.completion = point, None
            self.explorer.reset()
            self.progress.reset(self.started)
            self.subgoal_kind = 'PLANNING'
            self.path, self.last_plan = [], -float('inf')
            target = PoseStamped()
            target.header = message.header
            target.pose.position.x, target.pose.position.y = point
            target.pose.position.z, target.pose.orientation.w = self.grid.floor_z, 1.0
            self.target_pub.publish(target)
            rospy.loginfo('Ground goal accepted: goal_id=%s target=%s frame=%s', self.goal_id, point, self.frame)
            self.transition('ACTIVE', 'Goal accepted, including outside local map; selecting safe exploration subgoals')

    def cancel(self, request):
        with self.lock:
            self.goal = None
            self.transition('CANCELED', 'Explicit navigation cancel')
        return TriggerResponse(True, self.reason)

    def stop(self):
        message = TwistStamped()
        message.header.stamp, message.header.frame_id = rospy.Time.now(), 'base_link'
        self.command.publish(message)
        self.permission.publish(Bool(data=False))

    def publish_path(self):
        message = Path()
        message.header.stamp, message.header.frame_id = rospy.Time.now(), self.frame
        for point in self.path:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x, pose.pose.position.y = point
            pose.pose.position.z, pose.pose.orientation.w = self.grid.floor_z, 1.0
            message.poses.append(pose)
        self.path_pub.publish(message)

    def publish_map(self, now):
        message = OccupancyGrid()
        message.header.stamp, message.header.frame_id = rospy.Time.now(), self.frame
        message.info.resolution = self.grid.resolution
        message.info.width = message.info.height = self.grid.width
        message.info.origin.position.x, message.info.origin.position.y = self.grid.origin
        message.info.origin.position.z, message.info.origin.orientation.w = self.grid.floor_z, 1.0
        data = [-1] * (self.grid.width ** 2)
        for cell in self.grid.support:
            data[cell[1] * self.grid.width + cell[0]] = 100
        for cell in self.free:
            data[cell[1] * self.grid.width + cell[0]] = 0
        for cell in self.grid.obstacles:
            data[cell[1] * self.grid.width + cell[0]] = 100
        message.data = data
        self.map_pub.publish(message)

    def tick(self):
        now, wall = rospy.Time.now().to_sec(), time.monotonic()
        if now != self.last_clock:
            self.last_clock_wall = wall
        if now < self.last_clock:
            self.grid.support.clear()
            self.known_start = None
            self.explorer.visited.clear()
            self.grid.obstacles.clear()
            self.inputs.pop('cloud', None)
            self.goal = None
            self.transition('FAULT', 'Clock reset; map cleared, submit a new goal')
        self.last_clock = now
        if self.fresh('odom'):
            try:
                position, _ = self.position()
                if self.grid.recenter(position):
                    self.path = []
                    self.last_plan = self.last_grid = -float('inf')
            except (ValueError, KeyError):
                pass
        if now - self.last_grid >= 0.5 or now < self.last_grid:
            self.free = self.grid.navigable(now)
            self.publish_map(now)
            self.last_grid = now
        linear = angular = 0.0
        authorized = False
        if self.state == 'ACTIVE':
            try:
                if wall - self.last_clock_wall >= 0.5:
                    raise ValueError('Clock stopped')
                if not all(self.fresh(name) for name in ('odom', 'cloud', 'allowed', 'hybrid')):
                    raise ValueError('Localization, cloud, or mode feedback stale')
                if not self.inputs['allowed'][0].data or self.inputs['hybrid'][0].data.split(':')[0] not in ('GROUND_IDLE', 'GROUND_DRIVING'):
                    raise ValueError('Ground authority revoked')
                if self.mission_owned and not (self.fresh('mission') and self.inputs['mission'][0].data):
                    raise ValueError('Mission heartbeat lost')
                if wall - self.started > self.navigation_timeout:
                    raise ValueError('Navigation exceeded configured total wall-time timeout')
                position, yaw = self.position()
                self.progress.observe(position, wall)
                if now - self.last_plan >= 0.8:
                    old_endpoint = self.path[-1] if self.path else None
                    old_kind = self.subgoal_kind
                    self.path, self.subgoal_kind, self.reason = self.explorer.choose(position, self.goal, self.free, now)
                    if old_kind != self.subgoal_kind or old_endpoint is None or not self.path or math.dist(old_endpoint, self.path[-1]) > 0.05:
                        self.arrival = None
                        rospy.loginfo('Ground subgoal: goal_id=%s mode=%s previous=%s target=%s reason=%s',
                                      self.goal_id, self.subgoal_kind, old_endpoint,
                                      self.path[-1] if self.path else None, self.reason)
                    self.last_plan = now
                    self.publish_path()
                if not self.path:
                    self.arrival = None
                else:
                    linear, angular, arrived = track_path(position, yaw, self.path, self.grid, self.free)
                    velocity = self.inputs['odom'][0].twist.twist.linear
                    slow = math.hypot(velocity.x, velocity.y) < 0.05
                    if arrived and slow:
                        self.arrival = wall if self.arrival is None else self.arrival
                        if wall - self.arrival >= 0.8:
                            if self.subgoal_kind == 'EXPLORE':
                                self.explorer.mark_visited(self.path[-1], now)
                                self.path = []
                                self.arrival = None
                                self.reason = 'Observation frontier reached; retaining original goal and searching next frontier'
                            else:
                                self.completion = 'obstacle_approach' if self.subgoal_kind == 'APPROACH' else 'exact_goal'
                                self.transition('SUCCEEDED', 'Safe obstacle stand-off reached' if self.completion == 'obstacle_approach' else 'Requested goal reached with stationary dwell')
                                self.goal = None
                    else:
                        self.arrival = None
                    authorized = self.state == 'ACTIVE' and bool(self.path)
            except (ValueError, KeyError) as error:
                self.goal = None
                self.transition('FAULT', str(error))
        message = TwistStamped()
        message.header.stamp, message.header.frame_id = rospy.Time.now(), 'base_link'
        message.twist.linear.x, message.twist.angular.z = (linear, angular) if authorized else (0.0, 0.0)
        self.command.publish(message)
        self.permission.publish(Bool(data=authorized))
        self.status.publish(String(data=json.dumps(dict(state=self.state, goal_id=self.goal_id, reason=self.reason, requested_goal=self.requested_goal, subgoal=self.path[-1] if self.path else None, navigation_mode=self.subgoal_kind, completion=self.completion, explored_regions=len(self.progress.visited), progress_age=max(0.0, wall - self.progress.last_progress), supported_cells=len(self.grid.support), obstacle_cells=len(self.grid.obstacles), free_cells=len(self.free), mission_ready=self.fresh('mission') and self.inputs['mission'][0].data))))

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                self.tick()
            time.sleep(0.05)


if __name__ == '__main__':
    rospy.init_node('ground_navigation')
    GroundNavigation().run()
