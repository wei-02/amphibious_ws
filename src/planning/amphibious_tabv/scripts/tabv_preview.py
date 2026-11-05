#!/usr/bin/env python3
import json
import math
import os
import threading
import time

import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped, Point
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from mavros_msgs.msg import State
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs import point_cloud2
from std_msgs.msg import Bool, Header, String
from visualization_msgs.msg import Marker, MarkerArray
from tabv_plan_manage.msg import Bspline
from amphibious_tabv.ground_support import GroundSupport
from amphibious_tabv.cloud_array import xyz_array, xyz_bytes, ArrayVoxelCloud
from amphibious_tabv.ground_support_array import ArrayGroundSupport
from amphibious_tabv.preview_core import base_position, rotate, sample_bspline, VoxelCloud, GroundHeightReference, ground_search_reference


class Preview:
    def __init__(self):
        self.lock = threading.RLock()
        self.ground_cloud_lock = threading.Lock()
        self.map_epoch = 0
        self.worker_epoch = -1
        self.cloud_processing_seconds = 0.0
        self.publish_tf = bool(rospy.get_param('~publish_tf', True))
        self.source_frame, self.frame = rospy.get_param('~source_frame', 'camera_init'), 'tabv_map'
        with open(rospy.get_param('~mounts'), encoding='utf-8') as handle:
            mount = yaml.safe_load(handle)['mid360']
        if any(abs(value) > 1e-6 for value in mount['rpy']):
            raise ValueError('Preview requires the configured zero-rotation MID360 mount')
        self.offset, self.origin_z = mount['xyz'], mount['xyz'][2]
        self.floor_z = float(rospy.get_param('~floor_z', -0.2652)) + self.origin_z
        self.floor_tolerance = float(rospy.get_param('~floor_tolerance', 0.06))
        self.latest, self.previous_pose = {}, None
        self.voxels = VoxelCloud()
        self.support = GroundSupport(self.floor_z, **rospy.get_param('~ground_support', {}))
        self.support_radius = float(rospy.get_param('~support_radius', .3))
        self.require_ground_support = bool(rospy.get_param('~require_ground_support', True))
        self.height_reference = GroundHeightReference(float(rospy.get_param('~ground_height_maximum_bias', .15)))
        self.ground_height_enabled = bool(rospy.get_param('~ground_height_reference', False))
        self.raw_height = None
        self.parking_feedback = None
        self.air_execution = bool(rospy.get_param('~air_execution', False))
        self.ground_execution = bool(rospy.get_param('~ground_execution', False))
        self.hybrid_shadow = bool(rospy.get_param('~hybrid_shadow', False))
        self.ground_reference = rospy.get_param('~ground_reference', 'optimized')
        if self.ground_reference not in ('optimized', 'search'):
            raise ValueError('Invalid ground reference source')
        self.known_flat_ground = bool(rospy.get_param('~known_flat_ground', False))
        self.ground_ready = (False, 0.0)
        if self.ground_execution and (self.air_execution or not self.require_ground_support or not rospy.get_param('/use_sim_time', False)):
            raise RuntimeError('Ground execution requires simulation, strict support, and no air executor')
        if self.hybrid_shadow and (self.air_execution or self.ground_execution or not rospy.get_param('/use_sim_time', False)):
            raise RuntimeError('Hybrid shadow requires planning-only simulation with no executor')
        if self.known_flat_ground and not (self.ground_execution or self.hybrid_shadow):
            raise RuntimeError('Flat arena prior is restricted to explicit ground or hybrid-shadow simulation')
        if self.known_flat_ground:
            prior_world = os.path.realpath(rospy.get_param('~flat_prior_world', ''))
            expected_world = os.path.realpath(rospy.get_param('~flat_prior_expected_world', ''))
            if prior_world != expected_world or not os.path.isfile(prior_world):
                raise RuntimeError('Flat-floor prior only supports the unchanged default hybrid_arena world and spawn')
            rospy.logwarn('Using HUMAN-CONFIRMED FLAT hybrid_arena floor prior; not lidar-inferred support; never use on trenches')
        self.goal_height = float(rospy.get_param('~rviz_goal_height', 0.0))
        self.input_timeout = float(rospy.get_param('~input_timeout', 1.5))
        self.input_clear_delay = float(rospy.get_param('~input_clear_delay', 1.0))
        if self.input_timeout < 0.8:
            raise ValueError('input_timeout must be at least 0.8 seconds')
        if self.input_clear_delay < 0.5:
            raise ValueError('input_clear_delay must be at least 0.5 seconds')
        self.minimum_air_height = float(rospy.get_param('~minimum_air_height', .55))
        self.flight_ready = (False, 0.0)
        if self.air_execution and (not rospy.get_param('/use_sim_time', False) or self.require_ground_support):
            raise RuntimeError('Air execution requires explicit simulation and separate air-only planning')
        self.input_fault = ''
        self.flight_state, self.wheel_contact = None, None
        self.execution_active = (False, 0.0)
        self.support_pub = rospy.Publisher('/tabv/ground_support', OccupancyGrid, queue_size=1, latch=True)
        self.elevation_pub = rospy.Publisher('/tabv/ground_elevation', PointCloud2, queue_size=1)
        self.plan_state, self.raw_plan_state = 'WAIT_INPUT', 'WAIT_INPUT'
        self.last_plan, self.mode_counts = None, {}
        self.last_plan_wall, self.last_status_wall = 0.0, 0.0
        self.input_loss_wall = 0.0
        self.odom_pub = rospy.Publisher('/tabv/odom', Odometry, queue_size=1)
        self.cloud_pub = rospy.Publisher('/tabv/cloud', PointCloud2, queue_size=1)
        self.goal_pub = rospy.Publisher('/tabv/waypoints', Path, queue_size=1)
        self.ready_pub = rospy.Publisher('/tabv/input_ready', Bool, queue_size=1)
        self.status_pub = rospy.Publisher('/tabv/status', String, queue_size=1, latch=True)
        self.path_pub = rospy.Publisher('/tabv/trajectory', Path, queue_size=1, latch=True)
        self.air_path_pub = rospy.Publisher('/tabv/flight_trajectory', Path, queue_size=1, latch=True)
        self.ground_path_pub = rospy.Publisher('/tabv/ground_trajectory', Path, queue_size=1, latch=True)
        self.validated_pub = rospy.Publisher('/tabv/air_bspline', Bspline, queue_size=1)
        self.debug_path_pub = rospy.Publisher('/tabv/debug_trajectory', Path, queue_size=1, latch=True)
        self.diagnostic_pub = rospy.Publisher('/tabv/diagnostics', Marker, queue_size=1, latch=True)
        self.search_pub = rospy.Publisher('/tabv/search_path', Path, queue_size=1, latch=True)
        self.markers_pub = rospy.Publisher('/tabv/modes', MarkerArray, queue_size=1, latch=True)
        self.target_pub = rospy.Publisher('/tabv/requested_goal', PoseStamped, queue_size=1, latch=True)
        self.transform = tf2_ros.TransformBroadcaster()
        transform = TransformStamped()
        transform.header.stamp, transform.header.frame_id, transform.child_frame_id = rospy.Time.now(), self.source_frame, self.frame
        transform.transform.translation.z, transform.transform.rotation.w = -self.origin_z, 1.0
        if self.publish_tf:
            self.transform.sendTransform(transform)
        self.subscribers = [
            rospy.Subscriber('/flight/ready', Bool, self.flight_readiness, queue_size=1),
            rospy.Subscriber('/tabv_ground/ready', Bool, self.ground_readiness, queue_size=1),
            rospy.Subscriber('/ground/parking_brake_active', Bool, self.parking_state, queue_size=1),
            rospy.Subscriber('/iris_0/mavros/state', State, self.flight_feedback, queue_size=1),
            rospy.Subscriber('/ground/wheel_contact', Bool, self.contact_feedback, queue_size=1),
            rospy.Subscriber('/Odometry', Odometry, self.odometry, queue_size=1),
            rospy.Subscriber('/cloud_registered', PointCloud2, self.cloud, queue_size=1, buff_size=4194304),
            rospy.Subscriber('/tabv/rviz_goal', PoseStamped, self.goal, callback_args=True, queue_size=1),
            rospy.Subscriber('/tabv/goal_command', PoseStamped, self.goal, callback_args=False, queue_size=1),
            rospy.Subscriber('/tabv/bspline', Bspline, self.trajectory, queue_size=1),
            rospy.Subscriber('/tabv/planner_status', String, self.planner_status, queue_size=1)]
        execution_status_topic = rospy.get_param('~execution_status_topic', '')
        if execution_status_topic:
            self.subscribers.append(rospy.Subscriber(
                execution_status_topic, String, self.execution_status, queue_size=1))
        self.timer = rospy.Timer(rospy.Duration(0.1), self.tick)

    def flight_readiness(self, message):
        with self.lock:
            self.flight_ready = (message.data, time.monotonic())

    def ground_readiness(self, message):
        with self.lock:
            self.ground_ready = (message.data, time.monotonic())

    def flight_feedback(self, message):
        with self.lock:
            self.flight_state = (message, time.monotonic())

    def contact_feedback(self, message):
        with self.lock:
            self.wheel_contact = (message.data, time.monotonic())

    def parking_state(self, message):
        with self.lock:
            self.parking_feedback = (message.data, time.monotonic())

    def execution_status(self, message):
        try:
            state = json.loads(message.data).get('state')
        except (TypeError, ValueError):
            return
        with self.lock:
            self.execution_active = (state not in ('WAIT_PLAN', 'COMPLETE', 'FAULT', None), time.monotonic())

    def invalidate(self, reason):
        self.map_epoch += 1
        self.input_fault = reason
        self.latest.clear()
        self.previous_pose = None
        self.support.reset()
        self.voxels.cells.clear()
        self.clear_plan()

    def support_message(self, header):
        grid = OccupancyGrid(header=header)
        grid.info.resolution = self.support.resolution
        grid.info.width = grid.info.height = self.support.width
        grid.info.origin.position.x = grid.info.origin.position.y = self.support.origin
        grid.info.origin.position.z = self.floor_z
        grid.info.origin.orientation.w = 1.0
        grid.data = self.support.data
        return grid

    def valid(self, message):
        return message.header.frame_id == self.source_frame and -0.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < self.input_timeout

    def ready(self):
        return all(name in self.latest and time.monotonic() - self.latest[name][1] < self.input_timeout
                   and -0.05 <= (rospy.Time.now() - self.latest[name][0]).to_sec() < self.input_timeout
                   for name in ('odom', 'cloud'))

    def odometry(self, message):
        if not self.valid(message):
            return
        pose = message.pose.pose
        quaternion = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        try:
            position = base_position([pose.position.x, pose.position.y, pose.position.z], quaternion, self.offset, self.origin_z)
        except ValueError:
            with self.lock:
                self.invalidate('ODOM_INVALID_POSE')
            return
        if not all(math.isfinite(value) for value in position) or max(abs(value) for value in position[:2]) > 7.5:
            with self.lock:
                self.invalidate('ODOM_OUT_OF_BOUNDS')
            return
        with self.lock:
            self.raw_height = position[2]
            parked_on_floor = False
            if self.flight_state and self.wheel_contact:
                state, state_time = self.flight_state
                contact, contact_time = self.wheel_contact
                if (state.connected and not state.armed and contact
                        and time.monotonic() - state_time < 2.0
                        and time.monotonic() - contact_time < .5 and abs(position[2]) > .2):
                    self.invalidate('ODOM_INCONSISTENT_WITH_GROUND_CONTACT')
                    return
                parked_on_floor = (self.ground_height_enabled and state.connected and not state.armed
                                   and contact and time.monotonic() - state_time < 2.0
                                   and time.monotonic() - contact_time < .5
                                   and self.parking_feedback is not None and self.parking_feedback[0]
                                   and time.monotonic() - self.parking_feedback[1] < .5)
            try:
                position[2] = self.height_reference.update(position[2], parked_on_floor)
            except ValueError as error:
                self.invalidate(str(error))
                return
            if not -.06 <= position[2] <= 2.2:
                self.invalidate('ODOM_HEIGHT_OUT_OF_BOUNDS')
                return
            self.input_fault = ''
            transform = TransformStamped()
            transform.header.stamp = message.header.stamp
            transform.header.frame_id, transform.child_frame_id = self.source_frame, self.frame
            transform.transform.translation.z = -self.origin_z - self.height_reference.correction
            transform.transform.rotation.w = 1.0
            if self.publish_tf:
                self.transform.sendTransform(transform)
            stamp = message.header.stamp.to_sec()
            output = Odometry()
            output.header.stamp, output.header.frame_id, output.child_frame_id = message.header.stamp, self.frame, 'tabv_base_preview'
            output.pose.pose.position.x, output.pose.pose.position.y, output.pose.pose.position.z = position
            output.pose.pose.orientation = pose.orientation
            if self.previous_pose is not None:
                previous, previous_stamp = self.previous_pose
                delta = stamp - previous_stamp
                if 0.02 <= delta <= 0.5:
                    velocity = [(value - old) / delta for value, old in zip(position, previous)]
                    if math.sqrt(sum(value * value for value in velocity)) < 2.0:
                        output.twist.twist.linear.x, output.twist.twist.linear.y, output.twist.twist.linear.z = velocity
            self.previous_pose = (position, stamp)
            self.latest['odom'] = (message.header.stamp, time.monotonic())
            self.latest['pose'] = (position, quaternion)
            self.odom_pub.publish(output)

    def cloud(self, message):
        if not self.valid(message):
            return
        if self.ground_execution:
            self.ground_cloud(message)
            return
        with self.lock:
            if 'pose' not in self.latest:
                return
            position, quaternion = self.latest['pose']
            inverse = [-value for value in quaternion[:3]] + [quaternion[3]]
            if self.air_execution or self.ground_execution:
                points = np.asarray(list(point_cloud2.read_points(message, field_names=('x', 'y', 'z'), skip_nans=True)))
                if points.ndim != 2 or points.shape[1] != 3:
                    return
                points[:, 2] += self.origin_z + self.height_reference.correction
                points = points[np.isfinite(points).all(axis=1)]
                points = points[np.linalg.norm(points - position, axis=1) < 8.0]
                basis = np.asarray([rotate(axis, inverse) for axis in ([1, 0, 0], [0, 1, 0], [0, 0, 1])])
                local = (points - position) @ basis
                own_body = ((np.abs(local[:, 0]) < .38) & (np.abs(local[:, 1]) < .34)
                            & (local[:, 2] > -.2) & (local[:, 2] < .25))
                points = points[(~own_body) & (points[:, 2] > self.floor_z + self.floor_tolerance)]
                header = Header(stamp=message.header.stamp, frame_id=self.frame)
                self.air_obstacle_count = len(points)
                self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))
                self.latest['cloud'] = (message.header.stamp, time.monotonic())
                return
            points, ground_points = [], []
            for point in point_cloud2.read_points(message, field_names=('x', 'y', 'z'), skip_nans=True):
                candidate = [point[0], point[1], point[2] + self.origin_z + self.height_reference.correction]
                if not all(math.isfinite(value) for value in candidate):
                    continue
                if math.dist(candidate, position) > 8.0:
                    continue
                local = rotate([value - base for value, base in zip(candidate, position)], inverse)
                if (candidate[2] > self.floor_z + self.floor_tolerance
                        and abs(local[0]) < (0.38 if self.ground_execution or self.hybrid_shadow else 0.27)
                        and abs(local[1]) < (0.34 if self.ground_execution or self.hybrid_shadow else 0.25)
                        and -0.2 < local[2] < 0.25):
                    continue
                ground_points.append(candidate)
                if candidate[2] > self.floor_z + self.floor_tolerance:
                    points.append(candidate)
            accumulated = self.voxels.update(points, message.header.stamp.to_sec())
            self.support.update(ground_points, message.header.stamp.to_sec())
            if self.known_flat_ground:
                for index, value in enumerate(self.support.data):
                    center_x = self.support.origin + (index % self.support.width + .5) * self.support.resolution
                    center_y = self.support.origin + (index // self.support.width + .5) * self.support.resolution
                    if value == -1 and -1.6 < center_x < 6.8 and -1.6 < center_y < 6.6:
                        self.support.data[index] = 0
            header = Header(stamp=message.header.stamp, frame_id=self.frame)
            self.support_pub.publish(self.support_message(header))
            self.elevation_pub.publish(point_cloud2.create_cloud_xyz32(header, self.support.elevation))
            self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, accumulated))
            self.latest['cloud'] = (message.header.stamp, time.monotonic())

    def packed_cloud(self, header, points):
        width, data = xyz_bytes(points)
        fields = [PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
                  for index, name in enumerate(('x', 'y', 'z'))]
        return PointCloud2(header=header, height=1, width=width, fields=fields, is_bigendian=False,
                           point_step=12, row_step=12 * width, data=data, is_dense=True)

    def ground_cloud(self, message):
        if not self.ground_cloud_lock.acquire(False):
            return
        started = time.monotonic()
        try:
            with self.lock:
                if 'pose' not in self.latest or started - getattr(self, 'last_ground_cloud_wall', 0.0) < .2:
                    return
                self.last_ground_cloud_wall = started
                position, quaternion = self.latest['pose']
                position, quaternion = list(position), list(quaternion)
                correction, epoch = self.height_reference.correction, self.map_epoch
            if self.worker_epoch != epoch:
                self.worker_support = ArrayGroundSupport(self.floor_z, **rospy.get_param('~ground_support', {}))
                self.worker_voxels = ArrayVoxelCloud()
                self.worker_epoch = epoch
            points = xyz_array(message)
            points[:, 2] += self.origin_z + correction
            points = points[np.linalg.norm(points - position, axis=1) < 8.0]
            inverse = [-value for value in quaternion[:3]] + [quaternion[3]]
            basis = np.asarray([rotate(axis, inverse) for axis in ([1, 0, 0], [0, 1, 0], [0, 0, 1])])
            local = (points - position) @ basis
            own_body = ((np.abs(local[:, 0]) < .38) & (np.abs(local[:, 1]) < .34)
                        & (local[:, 2] > -.2) & (local[:, 2] < .25)
                        & (points[:, 2] > self.floor_z + self.floor_tolerance))
            points = points[~own_body]
            if len(points):
                _, indices = np.unique(np.floor(points / .04).astype(np.int32), axis=0, return_index=True)
                points = points[indices]
            self.worker_support.update(points, message.header.stamp.to_sec())
            if self.known_flat_ground:
                for index, value in enumerate(self.worker_support.data):
                    center_x = self.worker_support.origin + (index % self.worker_support.width + .5) * self.worker_support.resolution
                    center_y = self.worker_support.origin + (index // self.worker_support.width + .5) * self.worker_support.resolution
                    if value == -1 and -1.6 < center_x < 6.8 and -1.6 < center_y < 6.6:
                        self.worker_support.data[index] = 0
            obstacle_points = points[points[:, 2] > self.floor_z + self.floor_tolerance]
            accumulated = self.worker_voxels.update(obstacle_points, message.header.stamp.to_sec())
            support = GroundSupport(self.floor_z, **rospy.get_param('~ground_support', {}))
            support.data = list(self.worker_support.data)
            support.elevation = list(self.worker_support.elevation)
            header = Header(stamp=message.header.stamp, frame_id=self.frame)
            cloud = self.packed_cloud(header, accumulated)
            elevation = self.packed_cloud(header, support.elevation)
            with self.lock:
                if (epoch != self.map_epoch or abs(correction - self.height_reference.correction) > 1e-6
                        or not self.valid(message)):
                    return
                self.support = support
                self.ground_obstacle_count = len(self.worker_voxels.points)
                self.support_pub.publish(self.support_message(header))
                self.elevation_pub.publish(elevation)
                self.cloud_pub.publish(cloud)
                self.latest['cloud'] = (message.header.stamp, time.monotonic())
                self.cloud_processing_seconds = time.monotonic() - started
        except (ValueError, TypeError) as error:
            rospy.logwarn_throttle(2.0, 'Ground cloud rejected: %s', error)
        finally:
            self.ground_cloud_lock.release()

    def goal(self, message, from_rviz):
        with self.lock:
            if self.ground_execution and not (self.ground_ready[0] and time.monotonic() - self.ground_ready[1] < .5):
                rospy.logwarn('TABV ground goal refused: ground executor not ready')
                return
            if self.air_execution and not (self.flight_ready[0] and time.monotonic() - self.flight_ready[1] < 1.0):
                rospy.logwarn('TABV air goal refused: explicit takeoff and healthy flight HOLD/TRACKING required')
                return
            if not self.ready() or message.header.frame_id not in (self.source_frame, self.frame):
                rospy.logwarn('TABV preview goal rejected: fresh aligned odometry/cloud required')
                return
            if not -0.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < 2.0:
                return
            target = PoseStamped()
            target.header.stamp, target.header.frame_id = rospy.Time.now(), self.frame
            point = message.pose.position
            coordinates = [point.x, point.y, self.goal_height if from_rviz else point.z + (self.origin_z + self.height_reference.correction if message.header.frame_id == self.source_frame else 0.0)]
            if not all(math.isfinite(value) for value in coordinates) or max(abs(value) for value in coordinates[:2]) > 7.5 or not 0 <= coordinates[2] <= 2.2:
                rospy.logwarn('TABV preview goal rejected: outside configured planning bounds')
                return
            if self.ground_execution and abs(coordinates[2]) > .04:
                rospy.logwarn('TABV ground goal refused: non-ground target')
                return
            if self.air_execution and coordinates[2] < self.minimum_air_height:
                rospy.logwarn('TABV air goal refused: below minimum flight height')
                return
            target.pose.position.x, target.pose.position.y, target.pose.position.z = coordinates
            target.pose.orientation.w = 1.0
            path = Path(header=target.header, poses=[target])
            self.clear_plan()
            self.plan_state = 'WAIT_PLAN'
            self.target_pub.publish(target)
            self.goal_pub.publish(path)
            rospy.loginfo('TABV target=%s; air execution=%s', coordinates, self.air_execution)

    def planner_status(self, message):
        with self.lock:
            if self.raw_plan_state != message.data:
                rospy.loginfo('TABV planner status: %s (air execution=%s)', message.data, self.air_execution)
            self.raw_plan_state = message.data
            self.last_status_wall = time.monotonic()
            retain_ground = (self.ground_execution and message.data == 'NO_PATH'
                             and self.last_plan is not None and time.monotonic() - self.last_plan_wall <= 2.0)
            active_execution = self.execution_active[0] and time.monotonic() - self.execution_active[1] < 1.0
            retain_hybrid = (self.hybrid_shadow and self.last_plan is not None
                             and (message.data in ('NO_PATH', 'WAIT_INPUT')
                                  or active_execution and message.data in (
                                      'WAIT_GROUND_SUPPORT', 'TARGET_GROUND_UNSUPPORTED')))
            self.plan_state = 'PLAN_RETAINED' if retain_hybrid else message.data
            if message.data in ('NO_PATH', 'WAIT_INPUT', 'WAIT_GROUND_SUPPORT', 'TARGET_GROUND_UNSUPPORTED') and not (retain_ground or retain_hybrid):
                self.clear_plan()

    def trajectory(self, message):
        with self.lock:
            if not self.ready():
                return
            points = [[point.x, point.y, point.z] for point in message.pos_pts]
            try:
                samples = sample_bspline(points, message.knots, message.order)
                if self.ground_execution and self.ground_reference == 'search':
                    samples = ground_search_reference([[point.x, point.y, point.z] for point in message.search_points],
                                                      list(message.search_modes))
            except ValueError as error:
                rospy.logwarn('Invalid TABV preview spline: %s', error)
                return
            if self.require_ground_support and any(point[2] <= .12 and not self.support.traversable(point, self.support_radius) for point in samples):
                self.clear_plan()
                self.plan_state = 'REJECTED_UNSUPPORTED_TRAJECTORY'
                return
            if len(message.search_points) != len(message.search_modes) or any(mode not in (0, 1) for mode in message.search_modes):
                return
            header = Header(stamp=rospy.Time.now(), frame_id=self.frame)
            def path_of(values):
                path = Path(header=header)
                for value in values:
                    pose = PoseStamped(header=header)
                    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = value
                    pose.pose.orientation.w = 1.0
                    path.poses.append(pose)
                return path
            if self.ground_execution:
                if (not message.search_modes or any(mode != 0 for mode in message.search_modes)
                        or any(abs(point[2]) > .04 for point in samples)):
                    self.clear_plan()
                    self.plan_state = 'REJECTED_NON_GROUND_TRAJECTORY'
                    return
                ground_path = path_of(samples)
                ground_path.header.stamp = message.start_time
                self.ground_path_pub.publish(ground_path)
            if self.air_execution:
                if not message.search_modes or any(mode != 1 for mode in message.search_modes) or any(point[2] < self.minimum_air_height for point in samples):
                    self.clear_plan()
                    self.plan_state = 'REJECTED_NON_AIR_TRAJECTORY'
                    return
                self.air_path_pub.publish(path_of(samples))
                self.validated_pub.publish(message)
            elif self.require_ground_support:
                self.path_pub.publish(path_of(samples))
            else:
                self.debug_path_pub.publish(path_of(samples))
            self.search_pub.publish(path_of([[point.x, point.y, point.z] for point in message.search_points]))
            markers = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
            for index, (point, mode) in enumerate(zip(message.search_points, message.search_modes)):
                marker = Marker(header=header, ns='native_search_modes', id=index, type=Marker.SPHERE, action=Marker.ADD)
                marker.pose.position, marker.pose.orientation.w = point, 1.0
                marker.scale.x = marker.scale.y = marker.scale.z = 0.06
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = (1.0, 0.45, 0.0, 1.0) if mode else (0.1, 0.5, 1.0, 1.0)
                markers.markers.append(marker)
                if index and mode != message.search_modes[index - 1]:
                    label = Marker(header=header, ns='candidate_transitions', id=index, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
                    label.pose.position.x, label.pose.position.y, label.pose.position.z = point.x, point.y, point.z + 0.25
                    label.pose.orientation.w, label.scale.z, label.color.a = 1.0, 0.15, 1.0
                    label.color.r = label.color.g = label.color.b = 1.0
                    label.text = 'G -> A candidate' if mode else 'A -> G candidate'
                    markers.markers.append(label)
            self.markers_pub.publish(markers)
            self.last_plan = message.traj_id
            self.last_plan_wall = time.monotonic()
            self.mode_counts = {'ground': message.search_modes.count(0), 'air': message.search_modes.count(1)}

    def clear_plan(self):
        if self.last_plan is None:
            return
        self.markers_pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        empty = Path(header=Header(stamp=rospy.Time.now(), frame_id=self.frame))
        self.path_pub.publish(empty)
        self.debug_path_pub.publish(empty)
        self.air_path_pub.publish(empty)
        self.ground_path_pub.publish(empty)
        self.search_pub.publish(empty)
        self.last_plan, self.mode_counts = None, {}

    def show_diagnostic(self, state):
        descriptions = {
            'GROUND_HEIGHT_BIAS_EXCESSIVE': 'NO PATH: parked height bias exceeds calibration limit',
            'WAIT_GROUND_SUPPORT': 'NO PATH: start ground support unknown / insufficient',
            'TARGET_GROUND_UNSUPPORTED': 'NO PATH: target ground support unknown / blocked',
            'WAIT_INPUT': 'NO PATH: fresh valid odometry and cloud required',
            'WAIT_TARGET': 'Select a goal with 2D Nav Goal',
            'WAIT_PLAN': 'Goal received; waiting for planner result',
            'NO_PATH': 'NO PATH: search failed or optimized path rejected',
            'PLAN_READY': 'Planned path ready',
            'PLAN_RETAINED': 'Transient replan failed; retaining last validated path',
            'PLANNER_STALE': 'NO PATH: planner heartbeat stale',
            'TRAJECTORY_STALE': 'NO PATH: trajectory stale',
            'REJECTED_UNSUPPORTED_TRAJECTORY': 'NO PATH: optimized path crosses unsupported ground'}
        marker = Marker(header=Header(stamp=rospy.Time.now(), frame_id=self.frame),
                        ns='planning_diagnostic', id=0, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        position = self.latest.get('pose', ([0, 0, 0], None))[0]
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position[0], position[1], position[2] + .8
        marker.pose.orientation.w, marker.scale.z, marker.color.a = 1.0, .16, 1.0
        marker.color.r, marker.color.g, marker.color.b = (0.2, 1.0, .2) if state in ('PLAN_READY', 'PLAN_RETAINED') and self.require_ground_support else (1.0, .6, .1)
        mode = ('GROUND-ONLY EXECUTION' + (' / EXPLICIT FLAT FLOOR PRIOR' if self.known_flat_ground else ' / OBSERVED SUPPORT') if self.ground_execution else
                'AIR-ONLY SIM EXECUTION: NO GROUND / TRENCH TASKS' if self.air_execution else
                'HYBRID SHADOW: TABV SELECTS GROUND/AIR; NO ACTUATION' if self.hybrid_shadow else
                'STRICT SUPPORT PREVIEW' if self.require_ground_support else 'OBSTACLE-ONLY DEBUG: GROUND / TRENCH SAFETY NOT CHECKED')
        marker.text = mode + '\n' + descriptions.get(state, state) + ('\nExplicit /flight/takeoff required' if self.air_execution else '\nGround commands enabled only with fresh validated trajectory' if self.ground_execution else '\nNO ACTUATION')
        if self.input_fault:
            marker.text += '\n' + self.input_fault
        self.diagnostic_pub.publish(marker)

    def tick(self, event):
        with self.lock:
            ready = self.ready()
            if ready:
                self.input_loss_wall = 0.0
            elif not self.input_loss_wall:
                self.input_loss_wall = time.monotonic()
            input_outage = not ready and time.monotonic() - self.input_loss_wall >= self.input_clear_delay
            ground_planning_paused = bool(self.ground_execution and self.flight_state and self.flight_state[0].armed)
            self.ready_pub.publish(Bool(data=ready and not ground_planning_paused))
            planner_fresh = time.monotonic() - self.last_status_wall < 5.0
            trajectory_fresh = self.last_plan is not None and (
                self.hybrid_shadow or time.monotonic() - self.last_plan_wall < 5.0)
            if input_outage or not planner_fresh:
                self.clear_plan()
            if input_outage:
                if self.ground_execution and 'cloud' in self.latest:
                    self.latest.pop('cloud')
                    self.map_epoch += 1
                self.support.reset()
                self.support_pub.publish(self.support_message(Header(stamp=rospy.Time.now(), frame_id=self.frame)))
                self.elevation_pub.publish(point_cloud2.create_cloud_xyz32(
                    Header(stamp=rospy.Time.now(), frame_id=self.frame), []))
            state = self.plan_state if planner_fresh else 'PLANNER_STALE'
            if state == 'PLAN_READY' and not trajectory_fresh:
                state = 'TRAJECTORY_STALE'
            self.show_diagnostic(state if ready else 'WAIT_INPUT')
            self.status_pub.publish(String(data=json.dumps(dict(
                planning_only=not (self.air_execution or self.ground_execution), execution_enabled=self.air_execution or self.ground_execution,
                ground_planning_paused=ground_planning_paused, ground_execution=self.ground_execution, known_flat_ground=self.known_flat_ground, source_frame=self.source_frame, require_ground_support=self.require_ground_support,
                preview_mode='ground_only_sim_execution' if self.ground_execution else 'air_only_sim_execution' if self.air_execution else 'hybrid_shadow' if self.hybrid_shadow else 'strict_support' if self.require_ground_support else 'obstacle_only_debug', input_ready=ready,
                planner_state=state if ready else 'WAIT_INPUT', raw_planner_state=self.raw_plan_state,
                trajectory_fresh=trajectory_fresh and ready and planner_fresh,
                last_traj_id=self.last_plan,
                ground_reference=self.ground_reference, native_search_modes=self.mode_counts, obstacle_voxels=getattr(self, 'air_obstacle_count', 0) if self.air_execution else getattr(self, 'ground_obstacle_count', 0) if self.ground_execution else len(self.voxels.cells),
                cloud_processing_seconds=round(self.cloud_processing_seconds, 4),
                input_age={name: round(time.monotonic() - self.latest[name][1], 3) for name in ('odom', 'cloud') if name in self.latest},
                input_fault=self.input_fault, raw_base_height=self.raw_height,
                ground_height_correction=self.height_reference.correction, ground_height_anchor_active=self.height_reference.active, ground_supported_cells=self.support.data.count(0),
                ground_blocked_cells=self.support.data.count(100), ground_unknown_cells=self.support.data.count(-1),
                base_support_available='pose' in self.latest and self.support.traversable(self.latest['pose'][0], self.support_radius),
                map_semantics=('AIR-ONLY SIM: observed 3D obstacles, no ground or unknown-space safety certification' if self.air_execution else '3D obstacles plus conservative flat-ground support; ground unknown blocked, airborne unknown NOT certified'
                               if self.require_ground_support else 'OBSTACLE-ONLY DEBUG: ground support/trench and airborne unknown NOT certified')))))


if __name__ == '__main__':
    rospy.init_node('tabv_preview')
    Preview()
    rospy.spin()
