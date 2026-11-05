#!/usr/bin/env python3
import json
import math
import threading
import time
from bisect import bisect_right

import numpy as np
import yaml
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse
from tabv_plan_manage.msg import Bspline
from tf.transformations import quaternion_matrix
from amphibious_tabv.cloud_array import xyz_array
from amphibious_tabv.ground_support import GroundSupport
from amphibious_tabv.preview_core import base_position, sample_bspline


def project_search_modes(samples, search_points, search_modes):
    def cumulative_distances(points):
        distances = [0.0]
        for first, second in zip(points, points[1:]):
            distances.append(distances[-1] + float(np.linalg.norm(second - first)))
        return distances

    search_distances = cumulative_distances(search_points)
    sample_distances = cumulative_distances(samples)
    if search_distances[-1] <= 1e-6 or sample_distances[-1] <= 1e-6:
        raise ValueError('TABV mixed plan has zero path length')
    modes = []
    for distance in sample_distances:
        search_distance = distance * search_distances[-1] / sample_distances[-1]
        index = min(len(search_modes) - 1, bisect_right(search_distances, search_distance) - 1)
        modes.append(int(search_modes[index]))
    modes[0], modes[-1] = int(search_modes[0]), int(search_modes[-1])
    return modes


class TabvHybridExecutor:
    """Execute one validated TABV mixed path through the existing safety controllers."""

    def __init__(self):
        if not rospy.get_param('~simulation_only', False) or not rospy.get_param('/use_sim_time', False):
            raise RuntimeError('Mixed execution requires explicitly enabled simulation')
        self.frame = rospy.get_param('~execution_frame', 'tabv_map')
        self.plan_frame = rospy.get_param('~plan_frame', 'tabv_map')
        self.source_frame = rospy.get_param('~source_frame', 'tabv_sim_world')
        with open(rospy.get_param('~mounts'), encoding='utf-8') as handle:
            self.mount = yaml.safe_load(handle)['mid360']['xyz']
        self.takeoff_height = float(rospy.get_param('~takeoff_height', 0.5))
        self.ground_speed = float(rospy.get_param('~ground_speed', 0.22))
        self.ground_max_angular = float(rospy.get_param('~ground_max_angular', 0.85))
        self.ground_turn_gain = float(rospy.get_param('~ground_turn_gain', 2.2))
        self.ground_lookahead = float(rospy.get_param('~ground_lookahead', 0.35))
        self.waypoint_tolerance = float(rospy.get_param('~waypoint_tolerance', 0.22))
        self.transition_tolerance = float(rospy.get_param('~transition_tolerance', 0.12))
        self.air_tolerance = float(rospy.get_param('~air_tolerance', 0.12))
        self.plan_timeout = float(rospy.get_param('~plan_timeout', 300.0))
        self.require_ground_first = bool(rospy.get_param('~require_ground_first', True))
        self.lock = threading.RLock()
        self.points = []
        self.modes = []
        self.segments = []
        self.plan_key = None
        self.current_segment = 0
        self.current_index = 0
        self.state = 'WAIT_PLAN'
        self.reason = 'Waiting for a validated TABV mixed trajectory'
        self.pending_action = None
        self.action_result = None
        self.inputs = {}
        self.last_plan_wall = 0.0
        self.goal_stamp = None
        self.goal = None
        self.stage_wall = time.monotonic()
        self.obstacles = np.empty((0, 3))
        self.obstacle_half_extent = .5 * float(rospy.get_param('/tabv_planner/sdf_map/resolution', .15)) + 1e-6
        self.support = GroundSupport(-.1652)
        self.air_command = None
        self.air_command_stamp = None
        self.last_clock = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.ground_command = rospy.Publisher('/ground/cmd_vel_auto', TwistStamped, queue_size=1)
        self.ground_enabled = rospy.Publisher('/ground/auto_enabled', Bool, queue_size=1)
        self.air_active = rospy.Publisher('/tabv_hybrid/air_active', Bool, queue_size=1, latch=True)
        self.air_reference = rospy.Publisher('/tabv_hybrid/air_reference', PoseStamped, queue_size=1)
        self.status_pub = rospy.Publisher('/tabv_hybrid/execution_status', String, queue_size=1, latch=True)

        self.subscribers = [
            rospy.Subscriber('/tabv_hybrid/requested_goal', PoseStamped, self.new_goal, queue_size=1),
            rospy.Subscriber('/tabv_hybrid/map/occupancy_inflate', PointCloud2, self.map_callback, queue_size=1),
            rospy.Subscriber('/tabv_hybrid/ground_support', OccupancyGrid, self.support_callback, queue_size=1),
            rospy.Subscriber('/ground/cmd_vel_manual', TwistStamped, self.manual, queue_size=1),
            rospy.Subscriber('/tabv_hybrid/validated_bspline', Bspline, self.plan_callback, queue_size=1),
            rospy.Subscriber(rospy.get_param('~odometry_topic', '/tabv/sim_sensor_odometry'),
                             Odometry, self.odom_callback, queue_size=1),
            rospy.Subscriber('/hybrid/status', String, self.input_callback, callback_args='hybrid', queue_size=1),
            rospy.Subscriber('/hybrid/ground_allowed', Bool, self.input_callback, callback_args='ground_allowed', queue_size=1),
            rospy.Subscriber('/flight/status', String, self.input_callback, callback_args='flight', queue_size=1),
            rospy.Subscriber('/flight/ready', Bool, self.input_callback, callback_args='flight_ready', queue_size=1),
        ]
        self.takeoff = rospy.ServiceProxy('/hybrid/takeoff', Trigger)
        self.land = rospy.ServiceProxy('/hybrid/land', Trigger)
        self.cancel_service = rospy.Service('/tabv_hybrid/cancel', Trigger, self.cancel)
        rospy.on_shutdown(self.shutdown)

    def input_callback(self, message, name):
        with self.lock:
            self.inputs[name] = (message, time.monotonic())

    def odom_callback(self, message):
        if message.header.frame_id != self.source_frame or not -.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < .5:
            return
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z))
        try:
            converted = base_position([position.x, position.y, position.z],
                                      [orientation.x, orientation.y, orientation.z, orientation.w],
                                      self.mount, self.mount[2])
        except ValueError:
            return
        values = np.array(converted + [yaw], dtype=float)
        if not np.isfinite(values).all():
            return
        with self.lock:
            self.inputs['odom'] = (values, time.monotonic())

    def fresh(self, name, maximum=0.8):
        if name not in self.inputs:
            return False
        return time.monotonic() - self.inputs[name][1] <= maximum

    def text(self, name):
        if name not in self.inputs:
            return ''
        return self.inputs[name][0].data.split(':', 1)[0]

    def bool_value(self, name):
        return bool(self.inputs[name][0].data) if name in self.inputs else False

    def transform_point(self, point, transform):
        quaternion = transform.transform.rotation
        matrix = quaternion_matrix([quaternion.x, quaternion.y, quaternion.z, quaternion.w])[:3, :3]
        translation = transform.transform.translation
        return matrix.dot(np.asarray(point, dtype=float)) + np.array(
            [translation.x, translation.y, translation.z], dtype=float)

    def convert_plan(self, message):
        raw_points = np.asarray([[point.x, point.y, point.z] for point in message.search_points], dtype=float)
        raw_modes = np.asarray(list(message.search_modes), dtype=int)
        if raw_points.ndim != 2 or raw_points.shape[0] < 2:
            raise ValueError('TABV mixed plan has fewer than two search points')
        if raw_modes.shape[0] != raw_points.shape[0] or not np.isfinite(raw_points).all():
            raise ValueError('TABV mixed plan has invalid search modes or coordinates')
        if not np.all(np.isin(raw_modes, (0, 1))):
            raise ValueError('TABV mixed plan contains an unknown motion mode')
        if self.require_ground_first and raw_modes[0] != 0:
            raise ValueError('TABV mixed plan must start in ground mode')

        samples = np.asarray(sample_bspline(
            [[point.x, point.y, point.z] for point in message.pos_pts],
            list(message.knots), message.order), dtype=float)
        sample_modes = project_search_modes(samples, raw_points, raw_modes)

        if self.plan_frame == self.frame:
            points = samples
        else:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.frame, self.plan_frame, rospy.Time(0), rospy.Duration(0.15))
                points = np.asarray([self.transform_point(point, transform) for point in samples])
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as error:
                raise ValueError('Waiting for %s to %s transform: %s' % (
                    self.plan_frame, self.frame, error))

        filtered_points = [points[0]]
        filtered_modes = [sample_modes[0]]
        for point, mode in zip(points[1:], sample_modes[1:]):
            if np.linalg.norm(point - filtered_points[-1]) > 0.03 or int(mode) != filtered_modes[-1]:
                filtered_points.append(point)
                filtered_modes.append(int(mode))
        if len(filtered_points) < 2:
            raise ValueError('TABV mixed plan collapsed to one point')

        segments = []
        start = 0
        for index in range(1, len(filtered_modes)):
            if filtered_modes[index] != filtered_modes[start]:
                segments.append((filtered_modes[start], start, index - 1))
                start = index
        segments.append((filtered_modes[start], start, len(filtered_modes) - 1))
        if segments[0][0] != 0:
            raise ValueError('TABV mixed plan does not have a ground entry segment')
        return filtered_points, filtered_modes, segments

    def plan_callback(self, message):
        key = (int(message.traj_id), round(message.start_time.to_sec(), 3))
        with self.lock:
            if ((self.state != 'WAIT_PLAN' and not (self.state in ('GROUND', 'WAIT_GROUND') and self.reason.startswith('Stopped:'))) or self.goal_stamp is None or self.plan_key == key
                    or message.start_time.to_sec() < self.goal_stamp
                    or not -.1 <= (rospy.Time.now() - message.start_time).to_sec() < 1.5):
                return
        try:
            points, modes, segments = self.convert_plan(message)
        except ValueError as error:
            with self.lock:
                self.reason = str(error)
            return
        with self.lock:
            if self.state not in ('WAIT_PLAN', 'GROUND', 'WAIT_GROUND') or not self.fresh('odom'):
                return
            if (np.linalg.norm(points[0][:2] - self.inputs['odom'][0][:2]) > .5
                    or np.linalg.norm(points[-1] - self.goal) > .25 or modes[-1] != 0):
                self.reason = 'Reject discontinuous start or incomplete goal connection'
                return
            self.points, self.modes, self.segments = points, modes, segments
            self.plan_key = key
            self.current_segment = 0
            self.current_index = segments[0][1]
            self.last_plan_wall = self.last_plan_wall or time.monotonic()
            self.pending_action = None
            self.action_result = None
            self.set_state('GROUND', 'Validated TABV mixed plan accepted; ground segment is active')
            rospy.loginfo('TABV hybrid execution accepted traj=%d with modes=%s',
                          message.traj_id, [segment[0] for segment in segments])

    def set_state(self, state, reason):
        if self.state != state:
            rospy.loginfo('Hybrid execution %s: %s', state, reason)
            self.stage_wall = time.monotonic()
        self.state, self.reason = state, reason
        if state == 'FAULT':
            self.stop_ground()
            self.air_active.publish(Bool(data=False))
        self.status_pub.publish(String(data=json.dumps({
            'state': state,
            'reason': reason,
            'trajectory_id': self.plan_key[0] if self.plan_key else None,
            'segment': self.current_segment,
            'segment_count': len(self.segments),
            'mode': self.modes[self.current_index] if self.modes else None,
            'ground_allowed': self.bool_value('ground_allowed'),
            'hybrid': self.text('hybrid'),
            'flight': self.text('flight')
        }, sort_keys=True)))

    def publish_ground(self, linear, angular, enabled):
        message = TwistStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = 'base_link'
        message.twist.linear.x = float(linear)
        message.twist.angular.z = float(angular)
        self.ground_command.publish(message)
        self.ground_enabled.publish(Bool(data=bool(enabled)))

    def publish_air(self, point):
        message = PoseStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.frame
        message.pose.position.x, message.pose.position.y, message.pose.position.z = point
        message.pose.orientation.w = 1.0
        self.air_reference.publish(message)

    def stop_ground(self):
        self.publish_ground(0.0, 0.0, False)

    def start_action(self, name):
        if self.pending_action is not None:
            return
        self.pending_action = name
        self.action_result = None

        def worker():
            try:
                rospy.wait_for_service('/hybrid/' + name, timeout=5.0)
                response = (self.takeoff if name == 'takeoff' else self.land)()
                result = (bool(response.success), response.message)
            except (rospy.ROSException, rospy.ServiceException) as error:
                result = (False, str(error))
            with self.lock:
                self.action_result = result
                self.pending_action = None
        threading.Thread(target=worker, daemon=True).start()

    def action_failed(self, prefix):
        if self.action_result is None:
            return False
        success, message = self.action_result
        if success:
            self.action_result = None
            return False
        self.set_state('FAULT', prefix + ': ' + message)
        self.action_result = None
        return True

    def ground_command_for(self, current, target):
        delta = target[:2] - current[:2]
        distance = float(np.linalg.norm(delta))
        desired = math.atan2(delta[1], delta[0])
        error = math.atan2(math.sin(desired - current[3]), math.cos(desired - current[3]))
        angular = max(-self.ground_max_angular, min(self.ground_max_angular, self.ground_turn_gain * error))
        alignment = max(0.0, math.cos(error))
        linear = min(self.ground_speed, 0.7 * distance) * alignment
        if abs(error) > 1.15:
            linear = 0.0
        return linear, angular, distance

    def advance_ground(self, current):
        _, _, end = self.segments[self.current_segment]
        while self.current_index < end:
            if np.linalg.norm(current[:2] - self.points[self.current_index + 1][:2]) < self.ground_lookahead:
                self.current_index += 1
            else:
                break
        target = self.points[min(self.current_index + 1, end)]
        linear, angular, distance = self.ground_command_for(current, target)
        final_segment = self.current_segment + 1 >= len(self.segments)
        endpoint_tolerance = self.waypoint_tolerance if final_segment else self.transition_tolerance
        if self.current_index >= end - 1 and np.linalg.norm(current[:2] - self.points[end][:2]) <= endpoint_tolerance:
            self.current_index = end
            self.stop_ground()
            return True
        ground_target = target.copy()
        ground_target[2] = 0.0
        if not self.clear(current[:3], ground_target, ground=True):
            self.stop_ground()
            self.reason = 'Stopped: ground corridor blocked or map/support stale'
            return False
        self.publish_ground(linear, angular, True)
        return False

    def execute_ground(self, current):
        if not self.fresh('ground_allowed') or not self.bool_value('ground_allowed') or self.text('hybrid') not in ('GROUND_IDLE', 'GROUND_DRIVING'):
            self.stop_ground()
            self.set_state('WAIT_GROUND', 'Waiting for disarmed ground mode before driving')
            return
        reached = self.advance_ground(current)
        if not reached:
            return
        if self.current_segment + 1 >= len(self.segments):
            self.stop_ground()
            self.set_state('COMPLETE', 'Final ground segment reached')
            return
        next_mode = self.segments[self.current_segment + 1][0]
        if next_mode == 1:
            self.set_state('REQUEST_TAKEOFF', 'Ground transition point reached; requesting automatic takeoff')
        else:
            self.set_state('FAULT', 'Unexpected consecutive non-ground segment')

    def execute_takeoff(self):
        self.stop_ground()
        if self.action_failed('Automatic takeoff failed'):
            return
        if self.state == 'REQUEST_TAKEOFF':
            current = self.inputs['odom'][0][:3]
            elevated = current + np.array([0.0, 0.0, self.takeoff_height])
            if not self.clear(current, elevated) or not self.support.traversable(current[:2], .3):
                self.set_state('FAULT', 'Takeoff column is blocked, unknown or stale')
                return
            self.start_action('takeoff')
            self.set_state('WAIT_AIR', 'Takeoff requested once; waiting for airborne HOLD')
        elif (self.fresh('flight_ready') and self.bool_value('flight_ready')
              and self.text('hybrid') == 'AIRBORNE' and self.text('flight') in ('HOLD', 'TRACKING')):
            self.current_segment += 1
            self.current_index = self.segments[self.current_segment][1]
            _, _, end = self.segments[self.current_segment]
            while self.current_index < end and self.points[self.current_index][2] < self.takeoff_height:
                self.current_index += 1
            self.air_command = self.inputs['odom'][0][:3].copy()
            self.air_command_stamp = rospy.Time.now().to_sec()
            self.set_state('AIR', 'Airborne; following ordered TABV air samples')

    def execute_air(self, current):
        self.stop_ground()
        if self.text('hybrid') != 'AIRBORNE' or self.text('flight') not in ('HOLD', 'TRACKING'):
            self.set_state('FAULT', 'Airborne controller authority lost')
            return
        mode, _, end = self.segments[self.current_segment]
        if mode != 1:
            self.set_state('FAULT', 'Internal mixed plan segment mismatch')
            return
        target = self.points[self.current_index].copy()
        target[2] = max(target[2], .35)
        if self.current_index == end:
            target[:2] = self.points[self.segments[self.current_segment + 1][1]][:2]
        if not self.clear(current[:3], target):
            self.air_active.publish(Bool(data=False))
            self.air_command = current[:3].copy()
            self.air_command_stamp = rospy.Time.now().to_sec()
            self.reason = 'Holding: air corridor blocked or map stale'
            return
        now = rospy.Time.now().to_sec()
        delta = min(.1, max(0.0, now - self.air_command_stamp))
        self.air_command_stamp = now
        difference = target - self.air_command
        length = np.linalg.norm(difference)
        self.air_command += difference * min(1.0, .35 * delta / max(length, 1e-9))
        self.air_active.publish(Bool(data=True))
        self.publish_air(self.air_command)
        if (np.linalg.norm(current[:3] - target) > self.air_tolerance
                or np.linalg.norm(self.air_command - target) > .03):
            return
        if self.current_index < end:
            self.current_index += 1
            return
        landing = target.copy()
        landing[2] = 0.0
        if not self.clear(current[:3], landing) or not self.support.traversable(landing[:2], .3):
            self.set_state('FAULT', 'Landing column or support unavailable')
            return
        self.air_active.publish(Bool(data=False))
        self.set_state('REQUEST_LAND', 'Air endpoint reached; request automatic landing')

    def execute_land(self):
        self.stop_ground()
        self.air_active.publish(Bool(data=False))
        if self.action_failed('Automatic landing failed'):
            return
        if self.state == 'REQUEST_LAND':
            self.start_action('land')
            self.set_state('WAIT_LAND', 'Landing requested once; waiting for disarmed LANDED')
        elif self.text('hybrid') == 'GROUND_IDLE' and self.text('flight') == 'LANDED':
            self.current_segment += 1
            self.current_index = self.segments[self.current_segment][1]
            self.set_state('GROUND', 'Landed; continuing remaining TABV ground path')

    def tick(self):
        now = rospy.Time.now().to_sec()
        active = self.state not in ('WAIT_PLAN', 'COMPLETE', 'FAULT')
        if active:
            if (self.last_clock is not None and now < self.last_clock
                    or not all(self.fresh(name, 1.5) for name in ('odom', 'hybrid', 'flight'))
                    or self.text('hybrid') == 'FAULT' or self.text('flight') in ('FAULT', 'RELEASED')):
                self.set_state('FAULT', 'Feedback stale, clock reset or controller fault; inspect underlying status')
            elif self.state in ('WAIT_AIR', 'WAIT_LAND') and time.monotonic() - self.stage_wall > 100:
                self.set_state('FAULT', 'Mode transition timeout')
        self.last_clock = now
        if self.state not in ('COMPLETE', 'FAULT') and self.last_plan_wall and time.monotonic() - self.last_plan_wall > self.plan_timeout:
            self.stop_ground()
            self.air_active.publish(Bool(data=False))
            self.set_state('FAULT', 'Validated mixed plan expired before completion')
            return
        if self.state == 'WAIT_PLAN':
            self.stop_ground()
            self.air_active.publish(Bool(data=False))
        elif self.state in ('GROUND', 'WAIT_GROUND'):
            if self.fresh('ground_allowed') and self.bool_value('ground_allowed') and self.text('hybrid') in ('GROUND_IDLE', 'GROUND_DRIVING'):
                if self.state == 'WAIT_GROUND':
                    self.set_state('GROUND', 'Stopped: checking ground corridor after feedback recovery')
                if self.fresh('odom'):
                    self.execute_ground(self.inputs['odom'][0])
                else:
                    self.stop_ground()
                    self.set_state('WAIT_GROUND', 'Waiting for shared execution odometry')
            else:
                self.stop_ground()
                self.set_state('WAIT_GROUND', 'Waiting for disarmed ground mode before driving')
        elif self.state in ('REQUEST_TAKEOFF', 'WAIT_AIR'):
            self.execute_takeoff()
        elif self.state == 'AIR':
            if self.fresh('odom'):
                self.execute_air(self.inputs['odom'][0])
            else:
                self.air_active.publish(Bool(data=False))
                self.set_state('WAIT_AIR', 'Waiting for shared execution odometry')
        elif self.state in ('REQUEST_LAND', 'WAIT_LAND'):
            self.execute_land()
        elif self.state == 'COMPLETE':
            self.stop_ground()
            self.air_active.publish(Bool(data=False))
        elif self.state == 'FAULT':
            self.stop_ground()
            self.air_active.publish(Bool(data=False))
        self.status_pub.publish(String(data=json.dumps({
            'state': self.state, 'reason': self.reason,
            'trajectory_id': self.plan_key[0] if self.plan_key else None,
            'segment': self.current_segment, 'index': self.current_index, 'segment_count': len(self.segments),
            'mode': self.modes[self.current_index] if self.modes else None,
            'hybrid': self.text('hybrid'), 'flight': self.text('flight'),
            'input_age': {name: round(time.monotonic() - entry[1], 3) for name, entry in self.inputs.items()}
        }, sort_keys=True)))

    def new_goal(self, message):
        with self.lock:
            if message.header.frame_id != self.frame or not -.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < 1.0:
                return
            if self.state not in ('WAIT_PLAN', 'COMPLETE'):
                rospy.logwarn('Mixed execution keeps its accepted plan; cancel and restart on ground for another target')
                return
            if self.pending_action is not None or self.text('hybrid') != 'GROUND_IDLE':
                return
            position = message.pose.position
            self.goal = np.array([position.x, position.y, position.z])
            self.goal_stamp = message.header.stamp.to_sec()
            self.plan_key = None
            self.last_plan_wall = 0.0
            self.set_state('WAIT_PLAN', 'Waiting for a fresh full path to the new goal')

    def cancel(self, request):
        with self.lock:
            self.set_state('FAULT', 'Canceled; ground stopped and air reference withdrawn; inspect then land')
        try:
            rospy.wait_for_service('/flight/hold', timeout=1.0)
            rospy.ServiceProxy('/flight/hold', Trigger)()
        except (rospy.ROSException, rospy.ServiceException):
            pass
        return TriggerResponse(True, self.reason)

    def manual(self, message):
        if message.header.frame_id == 'base_link' and -.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < .3:
            self.cancel(None)

    def map_callback(self, message):
        if message.header.frame_id != self.frame or not -.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < 1.5:
            return
        points = xyz_array(message)
        points = points[np.isfinite(points).all(axis=1)]
        with self.lock:
            self.obstacles = points
            self.inputs['map'] = (None, time.monotonic())

    def support_callback(self, message):
        if (message.header.frame_id != self.frame or message.info.width != 80
                or message.info.height != 80 or len(message.data) != 6400
                or abs(message.info.resolution - .2) > 1e-6
                or abs(message.info.origin.position.x + 8) > 1e-6
                or abs(message.info.origin.position.y + 8) > 1e-6
                or not -.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < 1.5):
            return
        with self.lock:
            self.support.data = list(message.data)
            self.inputs['support'] = (None, time.monotonic())

    def clear(self, first, second, ground=False):
        if not self.fresh('map', 1.5) or not self.fresh('support', 1.5):
            return False
        count = max(2, int(math.ceil(np.linalg.norm(second - first) / .05)) + 1)
        for point in np.linspace(first, second, count):
            inside_start_voxel = np.all(np.abs(point - first) <= self.obstacle_half_extent)
            if (not inside_start_voxel
                    and np.any(np.all(np.abs(self.obstacles - point) <= self.obstacle_half_extent, axis=1))):
                return False
            if ground and not self.support.traversable(point[:2], .3):
                return False
        return True

    def shutdown(self):
        self.stop_ground()
        self.air_active.publish(Bool(data=False))

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                self.tick()
            time.sleep(.05)


if __name__ == '__main__':
    rospy.init_node('tabv_hybrid_executor')
    TabvHybridExecutor().run()
