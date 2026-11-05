#!/usr/bin/env python3
import json
import math
import threading
import time
from collections import deque

import numpy as np
import rosgraph
import rospy
import yaml
import tf2_ros
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, ParamValue, PositionTarget, State
from mavros_msgs.srv import CommandBool, ParamGet, ParamSet, SetMode
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse
from traj_utils.msg import Bspline

from amphibious_control.flight_core import Alignment, CubicTrajectory, LandingSettler, rotation, tabv_air_points


def vector(message):
    return np.array([message.x, message.y, message.z])


def pose(message):
    quaternion = message.orientation
    position = vector(message.position)
    if not np.isfinite(position).all():
        raise ValueError('Non-finite position')
    return position, rotation([quaternion.x, quaternion.y, quaternion.z, quaternion.w])


class EgoFlight:
    def __init__(self):
        if not rospy.get_param('~simulation_only', False) or not rospy.get_param('/use_sim_time', False):
            raise RuntimeError('Execution is restricted to explicitly enabled simulation with /clock')
        self.namespace = rospy.get_param('~mavros', '/iris_0/mavros').rstrip('/')
        self.require_mode_authorization = rospy.get_param('~require_mode_authorization', False)
        self.mode_authorization = (False, 0.0)
        self.mission_watchdog = rospy.get_param('~mission_watchdog', False)
        self.mission_authorization = (False, 0.0)
        self.settle_before_land = rospy.get_param('~settle_before_land', False)
        self.landing_speed = float(rospy.get_param('~landing_speed', 0.0))
        if not math.isfinite(self.landing_speed) or self.landing_speed != 0.0 and not 0.1 <= self.landing_speed <= 0.7:
            raise ValueError('landing_speed must be zero (unchanged) or between 0.1 and 0.7 m/s')
        self.landing_settler = None
        self.planner_source = rospy.get_param('~planner_source', 'ego')
        if self.planner_source not in ('ego', 'tabv_air_sim', 'tabv_hybrid'):
            raise ValueError('Unsupported planner source')
        self.minimum_tabv_height = float(rospy.get_param('~minimum_tabv_height', .55))
        self.tabv_status = ({}, 0.0)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.frame = rospy.get_param('~source_frame', 'camera_init')
        self.shared_sim_frame = bool(rospy.get_param('~shared_sim_frame', False))
        if self.shared_sim_frame and (self.frame != 'tabv_sim_world' or rospy.get_param('/tabv_sim_localization/pose_source', '') != 'gazebo_sim'):
            raise ValueError('Shared-frame feedback requires the explicit Gazebo truth localization')
        self.hover_thrust = float(rospy.get_param('~hover_thrust', 0.0))
        self.takeoff_timeout = float(rospy.get_param('~takeoff_timeout', 25.0))
        if not math.isfinite(self.hover_thrust) or self.hover_thrust != 0 and not .1 <= self.hover_thrust <= .9:
            raise ValueError('Invalid hover thrust')
        if not math.isfinite(self.takeoff_timeout) or not 10 <= self.takeoff_timeout <= 60:
            raise ValueError('Invalid takeoff timeout')
        self.height = float(rospy.get_param('~takeoff_height', 1.0))
        self.max_radius = float(rospy.get_param('~max_radius', 6.0))
        self.max_height = float(rospy.get_param('~max_height', 3.0))
        self.max_speed = float(rospy.get_param('~max_speed', 0.8))
        self.takeoff_speed = float(rospy.get_param('~takeoff_speed', 0.5))
        self.max_acceleration = float(rospy.get_param('~max_acceleration', 1.0))
        self.disagreement = float(rospy.get_param('~max_localization_disagreement', 0.6))
        if not 0.3 <= self.height <= self.max_height or self.max_radius <= 0:
            raise ValueError('Invalid flight envelope or takeoff height')
        if not math.isfinite(self.takeoff_speed) or not 0.0 < self.takeoff_speed <= self.max_speed:
            raise ValueError('Takeoff speed must be finite, positive and no greater than max_speed')
        with open(rospy.get_param('~mounts'), encoding='utf-8') as handle:
            mount = yaml.safe_load(handle)['mid360']
        if any(abs(value) > 1e-6 for value in mount['rpy']):
            raise ValueError('This simulation executor requires the current zero-rotation MID360 mount')
        self.mount = mount['xyz']
        self.lock = threading.RLock()
        self.stage = 'IDLE'
        self.reason = 'Waiting for explicit /flight/takeoff'
        self.inputs = {}
        self.history = deque(maxlen=200)
        self.alignment = None
        self.trajectory = None
        self.hybrid_reference = None
        self.hybrid_reference_wall = 0.0
        self.hybrid_air_active = False
        self.goal_stamp = None
        self.accept_goals = False
        self.last_goal_wall = 0.0
        self.service_busy = False
        self.last_service_wall = 0.0
        self.last_check_wall = 0.0
        self.landing_acknowledged = False
        self.conflicts = ['Waiting for publisher check']
        self.setpoint_topic = self.namespace + '/setpoint_raw/local'
        self.setpoints = rospy.Publisher(self.setpoint_topic, PositionTarget, queue_size=1)
        self.status = rospy.Publisher('/flight/status', String, queue_size=1, latch=True)
        self.ready = rospy.Publisher('/flight/ready', Bool, queue_size=1, latch=True)
        self.set_mode = rospy.ServiceProxy(self.namespace + '/set_mode', SetMode)
        self.arm = rospy.ServiceProxy(self.namespace + '/cmd/arming', CommandBool)
        self.get_param = rospy.ServiceProxy(self.namespace + '/param/get', ParamGet)
        self.set_param = rospy.ServiceProxy(self.namespace + '/param/set', ParamSet)
        self.subscribers = [
            rospy.Subscriber(self.namespace + '/state', State, self.receive, callback_args='state', queue_size=1),
            rospy.Subscriber(self.namespace + '/extended_state', ExtendedState, self.receive, callback_args='extended', queue_size=1),
            rospy.Subscriber(self.namespace + '/local_position/pose', PoseStamped, self.receive, callback_args='local', queue_size=1),
            rospy.Subscriber(self.namespace + '/local_position/velocity_local', TwistStamped, self.receive, callback_args='velocity', queue_size=1),
            rospy.Subscriber('/Odometry', Odometry, self.receive, callback_args='lio', queue_size=1),
            rospy.Subscriber('/cloud_registered', PointCloud2, self.receive, callback_args='cloud', queue_size=1),

        ]
        if self.planner_source == 'ego':
            self.subscribers.extend([rospy.Subscriber('/planning/goal', PoseStamped, self.goal, queue_size=1),
                                     rospy.Subscriber('/planning/bspline', Bspline, self.spline, queue_size=1)])
        elif self.planner_source == 'tabv_air_sim':
            from tabv_plan_manage.msg import Bspline as TabvBspline
            self.subscribers.extend([rospy.Subscriber('/tabv/requested_goal', PoseStamped, self.tabv_goal, queue_size=1),
                                     rospy.Subscriber('/tabv/air_bspline', TabvBspline, self.spline, queue_size=1),
                                     rospy.Subscriber('/tabv/status', String, self.planner_feedback, queue_size=1)])
        else:
            self.subscribers.extend([
                rospy.Subscriber('/tabv_hybrid/air_active', Bool, self.hybrid_active, queue_size=1),
                rospy.Subscriber('/tabv_hybrid/air_reference', PoseStamped, self.hybrid_reference_callback, queue_size=1),
            ])
        self.subscribers.append(rospy.Subscriber('/hybrid/takeoff_allowed', Bool, self.authorize, queue_size=1))
        self.subscribers.append(rospy.Subscriber('/mission/active', Bool, self.authorize_mission, queue_size=1))
        self.services = [rospy.Service('/flight/' + name, Trigger, callback) for name, callback in (
            ('prepare', self.prepare),
            ('takeoff', self.takeoff), ('hold', self.hold), ('resume', self.resume), ('land', self.land))]

    def authorize(self, message):
        with self.lock:
            self.mode_authorization = (message.data, time.monotonic())

    def hybrid_active(self, message):
        with self.lock:
            self.hybrid_air_active = message.data
            if not message.data:
                self.hybrid_reference = None

    def hybrid_reference_callback(self, message):
        with self.lock:
            if not self.hybrid_air_active or message.header.frame_id != 'tabv_map' or self.alignment is None:
                return
            age = (rospy.Time.now() - message.header.stamp).to_sec()
            position = vector(message.pose.position)
            if not -0.05 <= age < 0.5 or not np.isfinite(position).all():
                return
            try:
                transform = self.tf_buffer.lookup_transform(self.frame, 'tabv_map', rospy.Time(0), rospy.Duration(.05))
                translation = vector(transform.transform.translation)
                quaternion = transform.transform.rotation
                matrix = rotation([quaternion.x, quaternion.y, quaternion.z, quaternion.w])
                position = matrix @ position + translation + self.alignment.initial_rotation @ np.asarray(self.mount)
                local = self.tracking_reference(position)
                relative = local - self.origin
                if np.linalg.norm(relative[:2]) > self.max_radius or not -.2 <= relative[2] <= self.max_height:
                    raise ValueError('Hybrid reference outside flight envelope')
            except (ValueError, tf2_ros.TransformException) as error:
                rospy.logwarn_throttle(1.0, 'Reject hybrid reference: %s', error)
                return
            self.hybrid_reference = position
            self.hybrid_reference_wall = time.monotonic()

    def authorize_mission(self, message):
        with self.lock:
            self.mission_authorization = (message.data, time.monotonic())

    def authorized(self):
        mode = not self.require_mode_authorization or (
            self.mode_authorization[0] and time.monotonic() - self.mode_authorization[1] < 0.5)
        mission = not getattr(self, 'mission_watchdog', False) or (
            self.mission_authorization[0] and 0 <= time.monotonic() - self.mission_authorization[1] < 0.5)
        return mode and mission

    def receive(self, message, name):
        with self.lock:
            self.inputs[name] = (message, time.monotonic())
            if name == 'lio' and 'local' in self.inputs:
                local = self.inputs['local'][0]
                if abs((local.header.stamp - message.header.stamp).to_sec()) <= 0.15:
                    try:
                        lidar_position, lidar_rotation = pose(message.pose.pose)
                        local_position, local_rotation = pose(local.pose)
                        self.history.append((message.header.stamp.to_sec(), lidar_position, lidar_rotation,
                                             local_position, local_rotation))
                    except ValueError:
                        pass

    def health(self):
        now = rospy.Time.now()
        for name in ('state', 'extended', 'local', 'lio', 'cloud'):
            if name not in self.inputs:
                return 'Missing ' + name
            message, received = self.inputs[name]
            max_wall_age = 15.0 if name in ('state', 'extended') else 3.0
            max_sim_age = 3.0 if name in ('state', 'extended') else 1.0
            if time.monotonic() - received > max_wall_age or not -0.05 <= (now - message.header.stamp).to_sec() <= max_sim_age:
                return 'Stale or future-dated ' + name
        if not self.inputs['state'][0].connected:
            return 'FCU disconnected'
        lidar = self.inputs['lio'][0]
        cloud = self.inputs['cloud'][0]
        if lidar.header.frame_id != self.frame or lidar.child_frame_id != 'body' or cloud.header.frame_id != self.frame:
            return 'LIO frame mismatch'
        if cloud.width * cloud.height == 0:
            return 'Empty point cloud'
        local = self.inputs['local'][0]
        if abs((local.header.stamp - lidar.header.stamp).to_sec()) > 0.2:
            return 'LIO and PX4 poses are not time-aligned'
        try:
            lidar_position, lidar_rotation = pose(lidar.pose.pose)
            local_position, local_rotation = pose(local.pose)
        except ValueError as error:
            return str(error)
        if self.alignment is not None:
            mapped = self.alignment.measured_base(lidar_position, lidar_rotation)
            if np.linalg.norm(mapped - local_position) > self.disagreement:
                return 'LIO/PX4 disagreement exceeds limit; check localization'
            orientation_error = self.alignment.rotation @ lidar_rotation @ local_rotation.T
            if math.acos(np.clip((np.trace(orientation_error) - 1) / 2, -1.0, 1.0)) > math.radians(15):
                return 'LIO/PX4 orientation disagreement exceeds 15 degrees'
            displacement = local_position - self.origin
            if np.linalg.norm(displacement[:2]) > self.max_radius or not -0.3 < displacement[2] < self.max_height + 0.3:
                return 'Vehicle outside flight envelope'
        return ''

    def check_publishers(self):
        try:
            publishers, _, services = rosgraph.Master(rospy.get_name()).getSystemState()
            if not any(name == '/gazebo/get_world_properties' for name, _ in services):
                self.conflicts = ['Gazebo service missing; not a verified simulation graph']
                return
            prefix = self.namespace + '/'
            target_topics = ('setpoint_raw/', 'setpoint_position/', 'setpoint_velocity/',
                             'setpoint_attitude/', 'setpoint_accel/', 'setpoint_trajectory/')
            self.conflicts = [name + ':' + node for name, nodes in publishers
                              if any(name.startswith(prefix + topic) for topic in target_topics)
                              and not name.startswith(prefix + 'setpoint_raw/target_')
                              and not name.startswith(prefix + 'setpoint_position/target_')
                              for node in nodes if node != rospy.get_name() and node != self.namespace]
        except Exception as error:
            self.conflicts = ['Cannot verify exclusive control: ' + str(error)]

    def transition(self, stage, reason):
        if stage in ('FAULT', 'RELEASED', 'LANDED'):
            self.accept_goals = False
            self.goal_stamp = None
            self.trajectory = None
        if stage == 'FAULT' and 'local' in self.inputs:
            position = vector(self.inputs['local'][0].pose.position)
            if np.isfinite(position).all():
                self.reference = position
        self.stage = stage
        self.reason = reason
        self.stage_started = rospy.Time.now().to_sec()
        rospy.loginfo('Flight %s: %s', stage, reason)

    def takeoff(self, request):
        with self.lock:
            if not self.authorized():
                return TriggerResponse(False, 'Takeoff requires fresh hybrid authorization after stopping')
            if self.stage not in ('IDLE', 'LANDED'):
                return TriggerResponse(False, 'Takeoff requires IDLE or confirmed LANDED')
            self.check_publishers()
            error = self.health()
            if error or self.conflicts:
                return TriggerResponse(False, error or '; '.join(self.conflicts))
            if self.inputs['state'][0].armed or self.inputs['extended'][0].landed_state != ExtendedState.LANDED_STATE_ON_GROUND:
                return TriggerResponse(False, 'Takeoff requires a disarmed vehicle on ground')
            try:
                parameter = self.get_param('COM_RCL_EXCEPT')
                if not parameter.success or not parameter.value.integer & 4:
                    return TriggerResponse(False, 'No-RC simulator needs explicit /flight/prepare first')
            except rospy.ServiceException as error:
                return TriggerResponse(False, 'Cannot verify simulation RC configuration: ' + str(error))
            recent = [entry for entry in self.history if entry[0] >= self.history[-1][0] - 2.0] if self.history else []
            if len(recent) < 10 or recent[-1][0] - recent[0][0] < 1.0:
                return TriggerResponse(False, 'Need at least one second of synchronized stationary poses')
            lio_motion = max(np.linalg.norm(entry[1] - recent[-1][1]) for entry in recent)
            px4_motion = max(np.linalg.norm(entry[3] - recent[-1][3]) for entry in recent)
            if max(lio_motion, px4_motion) > 0.15:
                return TriggerResponse(False, 'Position is not stationary: LIO=%.3f m, PX4=%.3f m over %.2f simulation seconds; limit=0.150 m' % (lio_motion, px4_motion, recent[-1][0] - recent[0][0]))
            latest = recent[-1]
            try:
                if self.shared_sim_frame:
                    self.alignment = Alignment.shared_simulation(latest[2], self.mount)
                else:
                    self.alignment = Alignment(latest[1], latest[2], latest[3], latest[4], self.mount)
            except ValueError as error:
                return TriggerResponse(False, str(error))
            self.origin = latest[3].copy()
            self.reference = self.origin.copy()
            if self.shared_sim_frame:
                self.takeoff_reference = latest[1].copy()
                self.target = self.takeoff_reference + np.array([0.0, 0.0, self.height])
            else:
                self.takeoff_reference = None
                self.target = self.origin + np.array([0.0, 0.0, self.height])
            self.yaw = math.atan2(latest[4][1, 0], latest[4][0, 0])
            self.trajectory = None
            self.goal_stamp = None
            self.accept_goals = False
            self.stream_count = 0
            self.landing_acknowledged = False
            self.transition('PRESTREAM', 'Explicit takeoff requested; streaming ground hold first')
            return TriggerResponse(True, 'Accepted: prestream, OFFBOARD, arm, then slow vertical ascent')

    def prepare(self, request):
        with self.lock:
            self.check_publishers()
            if self.stage not in ('IDLE', 'LANDED') or self.conflicts or 'state' not in self.inputs:
                return TriggerResponse(False, 'Prepare requires IDLE/LANDED and exclusive simulation control')
            state, received = self.inputs['state']
            if not state.connected or state.armed or time.monotonic() - received > 15:
                return TriggerResponse(False, 'Prepare requires a connected, disarmed simulated FCU')
            try:
                current = self.get_param('COM_RCL_EXCEPT')
                if not current.success:
                    return TriggerResponse(False, 'Cannot read COM_RCL_EXCEPT; no parameter was changed')
                value = int(current.value.integer) | 4
                result = self.set_param('COM_RCL_EXCEPT', ParamValue(integer=value, real=0.0))
                if not result.success or result.value.integer != value:
                    return TriggerResponse(False, 'PX4 did not confirm the requested simulation parameter')
                if getattr(self, 'hover_thrust', 0.0):
                    before_hover = self.get_param('MPC_THR_HOVER')
                    if not before_hover.success:
                        return TriggerResponse(False, 'Cannot verify MPC_THR_HOVER')
                    hover = self.set_param('MPC_THR_HOVER', ParamValue(integer=0, real=self.hover_thrust))
                    if not hover.success or abs(hover.value.real - self.hover_thrust) > .001:
                        return TriggerResponse(False, 'PX4 did not confirm MPC_THR_HOVER')
                    rospy.logwarn('Simulation MPC_THR_HOVER: %.3f -> %.3f', before_hover.value.real, self.hover_thrust)
                if self.landing_speed:
                    crawl = self.get_param('MPC_LAND_CRWL')
                    if not crawl.success or not math.isfinite(crawl.value.real):
                        return TriggerResponse(False, 'Cannot verify MPC_LAND_CRWL; landing speed unchanged')
                    if self.landing_speed < max(crawl.value.real, 0.1):
                        return TriggerResponse(False, 'landing_speed must be at least MPC_LAND_CRWL (%.3f m/s)' % crawl.value.real)
                    before = self.get_param('MPC_LAND_SPEED')
                    if not before.success:
                        return TriggerResponse(False, 'Cannot verify MPC_LAND_SPEED')
                    landed = self.set_param('MPC_LAND_SPEED', ParamValue(integer=0, real=self.landing_speed))
                    if not landed.success or abs(landed.value.real - self.landing_speed) > 0.001:
                        return TriggerResponse(False, 'PX4 did not confirm MPC_LAND_SPEED')
                    rospy.logwarn('Simulation MPC_LAND_SPEED: %.3f -> %.3f m/s', before.value.real, self.landing_speed)
                message = 'Simulation COM_RCL_EXCEPT: %d -> %d; only OFFBOARD no-RC bit enabled' % (current.value.integer, value)
                rospy.logwarn(message)
                return TriggerResponse(True, message)
            except rospy.ServiceException as error:
                return TriggerResponse(False, str(error))

    def hold(self, request):
        with self.lock:
            if self.stage not in ('HOLD', 'TRACKING', 'TAKEOFF'):
                return TriggerResponse(False, 'Hold requires airborne executor control')
            self.reference = vector(self.inputs['local'][0].pose.position)
            self.trajectory = None
            self.goal_stamp = None
            self.accept_goals = False
            self.transition('HOLD', 'Paused; call /flight/resume before sending a new goal')
            return TriggerResponse(True, self.reason)

    def resume(self, request):
        with self.lock:
            error = self.health()
            if self.stage != 'HOLD' or error or self.conflicts:
                return TriggerResponse(False, error or 'Resume requires healthy, exclusive HOLD')
            self.accept_goals = True
            self.goal_stamp = None
            return TriggerResponse(True, 'Ready for a NEW goal; previous trajectory will not resume')

    def land(self, request):
        with self.lock:
            if self.stage in ('IDLE', 'RELEASED', 'LANDED') or 'local' not in self.inputs:
                return TriggerResponse(False, 'Executor does not own airborne control')
            self.reference = vector(self.inputs['local'][0].pose.position)
            self.trajectory = None
            self.accept_goals = False
            self.landing_settler = LandingSettler(rospy.Time.now().to_sec()) if self.settle_before_land and self.stage in ('HOLD', 'TRACKING') else None
            self.landing_acknowledged = False
            self.transition('LANDING', 'Hold to reduce velocity before AUTO.LAND' if self.landing_settler else 'Explicit AUTO.LAND request')
            return TriggerResponse(True, 'Landing requested; verify mode and touchdown')

    def goal(self, message):
        with self.lock:
            if not self.accept_goals or self.stage not in ('HOLD', 'TRACKING') or self.health() or self.conflicts:
                return
            if message.header.frame_id == self.frame:
                self.goal_stamp = message.header.stamp.to_sec()
                self.last_goal_wall = time.monotonic()
                if self.planner_source == 'tabv_air_sim':
                    self.reference = vector(self.inputs['local'][0].pose.position)
                    self.trajectory = None
                    self.transition('HOLD', 'New TABV goal received; hold until its validated trajectory arrives')

    def planner_feedback(self, message):
        with self.lock:
            try:
                self.tabv_status = (json.loads(message.data), time.monotonic())
            except ValueError:
                self.tabv_status = ({}, 0.0)

    def tabv_goal(self, message):
        if message.header.frame_id != 'tabv_map':
            return
        target = PoseStamped()
        target.header.stamp, target.header.frame_id = message.header.stamp, self.frame
        self.goal(target)

    def tracking_reference(self, position):
        if not self.shared_sim_frame:
            return self.alignment.reference(position)
        lidar_position, lidar_rotation = pose(self.inputs['lio'][0].pose.pose)
        return self.alignment.shared_reference(position, lidar_position, lidar_rotation,
                                               vector(self.inputs['local'][0].pose.position), self.disagreement)

    def spline(self, message):
        with self.lock:
            if not self.accept_goals or self.stage not in ('HOLD', 'TRACKING') or self.goal_stamp is None:
                return
            if self.health() or self.conflicts:
                return
            start = message.start_time.to_sec()
            elapsed = rospy.Time.now().to_sec() - start
            if start < self.goal_stamp - 0.05 or not -0.1 <= elapsed <= 0.5:
                return
            try:
                points = np.asarray([[point.x, point.y, point.z] for point in message.pos_pts])
                if self.planner_source == 'tabv_air_sim':
                    transform = self.tf_buffer.lookup_transform(self.frame, 'tabv_map', message.start_time, rospy.Duration(.05))
                    translation = vector(transform.transform.translation)
                    quaternion = transform.transform.rotation
                    matrix = rotation([quaternion.x, quaternion.y, quaternion.z, quaternion.w])
                    points = tabv_air_points(points, message.knots, message.order, message.search_modes,
                                             self.minimum_tabv_height, translation, matrix, self.alignment)
                trajectory = CubicTrajectory(points, message.knots, message.order)
                trajectory.validate(self.alignment, self.origin, self.max_radius, self.max_height,
                                    self.max_speed, self.max_acceleration)
                reference = self.tracking_reference(trajectory.sample(max(0.0, elapsed))[0])
                if np.linalg.norm(reference - vector(self.inputs['local'][0].pose.position)) > 0.8:
                    raise ValueError('Trajectory start too far from current vehicle')
                if np.linalg.norm(reference - self.reference) > 0.5:
                    raise ValueError('Discontinuous trajectory handover')
            except (ValueError, tf2_ros.TransformException) as error:
                rospy.logwarn('Reject B-spline: %s', error)
                return
            self.trajectory = trajectory
            self.trajectory_started = start
            self.transition('TRACKING', 'Following ' + self.planner_source + ' B-spline in aligned PX4 ENU frame')

    def request(self, mode=None, arm=False):
        if self.service_busy or time.monotonic() - self.last_service_wall < 1.0:
            return
        self.last_service_wall = time.monotonic()
        self.service_busy = True

        def worker():
            try:
                with self.lock:
                    expected = 'LANDING' if mode == 'AUTO.LAND' else 'STARTING'
                    if self.stage != expected or self.conflicts:
                        return
                    if mode != 'AUTO.LAND' and not self.authorized():
                        return
                    if arm and (self.inputs['state'][0].mode != 'OFFBOARD' or self.health()):
                        return
                response = self.arm(True) if arm else self.set_mode(base_mode=0, custom_mode=mode)
                rospy.loginfo('FCU request %s: %s', 'arm' if arm else mode, response)
                if not (response.success if arm else response.mode_sent):
                    rospy.logwarn('FCU rejected %s', 'arm' if arm else mode)
            except rospy.ServiceException as error:
                rospy.logwarn('FCU service failed: %s', error)
            finally:
                self.service_busy = False

        threading.Thread(target=worker, daemon=True).start()

    def publish(self, velocity):
        if not np.isfinite(self.reference).all() or not np.isfinite(velocity).all():
            self.accept_goals = False
            self.transition('RELEASED', 'Non-finite setpoint blocked; leave native FCU failsafe')
            return
        message = PositionTarget()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.inputs['local'][0].header.frame_id
        # MAVROS 接收 ROS ENU 数值并转换到飞控 NED；这里不能再次手工交换坐标轴。
        message.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        message.type_mask = (PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY |
                             PositionTarget.IGNORE_AFZ | PositionTarget.IGNORE_YAW_RATE)
        message.position.x, message.position.y, message.position.z = self.reference
        message.velocity.x, message.velocity.y, message.velocity.z = velocity
        message.yaw = self.yaw
        self.setpoints.publish(message)

    def tick(self, delta):
        with self.lock:
            if time.monotonic() - self.last_check_wall > 1.0:
                self.check_publishers()
                self.last_check_wall = time.monotonic()
            active = self.stage not in ('IDLE', 'LANDED', 'RELEASED')
            if active:
                state = self.inputs.get('state', (None,))[0]
                if self.conflicts:
                    self.accept_goals = False
                    self.transition('RELEASED', 'Controller conflict; cease publishing: ' + '; '.join(self.conflicts))
                elif self.stage not in ('FAULT', 'LANDING') and not self.authorized():
                    self.accept_goals = False
                    self.transition('FAULT' if state and state.armed else 'RELEASED',
                                    'Hybrid/mission authority expired; ground remains inhibited')
                elif self.stage in ('TAKEOFF', 'HOLD', 'TRACKING', 'FAULT') and (not state.armed or state.mode != 'OFFBOARD'):
                    self.accept_goals = False
                    self.transition('RELEASED', 'FCU left armed OFFBOARD; never automatically reclaim control')
                elif self.stage not in ('FAULT', 'LANDING'):
                    error = self.health()
                    if error:
                        self.reference = vector(self.inputs['local'][0].pose.position)
                        self.trajectory = None
                        self.accept_goals = False
                        self.transition('FAULT', error + '; holding PX4 position, land or inspect')
            if self.planner_source == 'tabv_air_sim' and self.stage == 'TRACKING':
                status, received = self.tabv_status
                if (time.monotonic() - received > 1.5 or not status.get('input_ready')
                        or status.get('planner_state') in ('NO_PATH', 'WAIT_INPUT', 'PLANNER_STALE', 'REJECTED_NON_AIR_TRAJECTORY')):
                    self.reference = vector(self.inputs['local'][0].pose.position)
                    self.trajectory = None
                    self.goal_stamp = None
                    self.transition('HOLD', 'TABV planning unavailable: state=%s input=%s heartbeat_age=%.3f; select a new goal or land' % (status.get('planner_state'), status.get('input_ready'), time.monotonic() - received))
            if self.planner_source == 'tabv_hybrid' and self.stage in ('HOLD', 'TRACKING'):
                reference = self.hybrid_reference
                fresh = (self.hybrid_air_active and reference is not None
                         and time.monotonic() - self.hybrid_reference_wall < 0.5)
                if fresh:
                    if self.stage == 'HOLD':
                        self.transition('TRACKING', 'Following hybrid air-mode reference')
                elif self.stage == 'TRACKING':
                    self.reference = vector(self.inputs['local'][0].pose.position)
                    self.transition('HOLD', 'Hybrid air reference stopped; holding before handover')
            velocity = np.zeros(3)
            elapsed = 0.0
            now = rospy.Time.now().to_sec()
            if self.stage == 'PRESTREAM':
                self.stream_count += 1
                if now - self.stage_started >= 2.0 and self.stream_count >= 60:
                    self.transition('STARTING', 'Requesting OFFBOARD, then arming')
            elif self.stage == 'STARTING':
                state = self.inputs['state'][0]
                if now - self.stage_started > 15:
                    self.accept_goals = False
                    self.transition('FAULT', 'OFFBOARD/arming timeout; no automatic retry after timeout')
                elif state.mode != 'OFFBOARD':
                    self.request(mode='OFFBOARD')
                elif not state.armed:
                    self.request(arm=True)
                else:
                    self.transition('TAKEOFF', 'Vertical ascent at at most %.2f m/s; not obstacle planned' % self.takeoff_speed)
            elif self.stage == 'TAKEOFF':
                if self.shared_sim_frame:
                    remaining = self.target[2] - self.takeoff_reference[2]
                    increment = min(max(remaining, 0.0), self.takeoff_speed * delta)
                    self.takeoff_reference[2] += increment
                    self.reference = self.tracking_reference(self.takeoff_reference)
                    velocity = self.alignment.vector(
                        [0.0, 0.0, increment / delta if delta > 0 else 0.0])
                    lidar_position, _ = pose(self.inputs['lio'][0].pose.pose)
                    takeoff_error = np.linalg.norm(lidar_position - self.target)
                else:
                    remaining = self.target[2] - self.reference[2]
                    increment = min(max(remaining, 0.0), self.takeoff_speed * delta)
                    self.reference[2] += increment
                    velocity[2] = increment / delta if delta > 0 else 0.0
                    takeoff_error = np.linalg.norm(
                        vector(self.inputs['local'][0].pose.position) - self.target)
                if takeoff_error < 0.15 and remaining < 0.01:
                    self.accept_goals = True
                    self.transition('HOLD', 'Takeoff complete; ready for RViz or coordinate goal')
                elif now - self.stage_started > getattr(self, 'takeoff_timeout', 25.0):
                    self.accept_goals = False
                    self.transition('FAULT', 'Takeoff timeout')
            elif self.stage == 'TRACKING':
                if self.planner_source == 'tabv_hybrid':
                    self.reference = self.tracking_reference(self.hybrid_reference)
                else:
                    elapsed = now - self.trajectory_started
                    position, derivative, _ = self.trajectory.sample(max(0.0, elapsed))
                    self.reference = self.tracking_reference(position)
                    velocity = self.alignment.vector(derivative)
                if np.linalg.norm(self.reference - vector(self.inputs['local'][0].pose.position)) > 1.0:
                    self.reference = vector(self.inputs['local'][0].pose.position)
                    self.accept_goals = False
                    velocity[:] = 0
                    self.transition('FAULT', 'Tracking error exceeds 1 metre')
                elif self.planner_source != 'tabv_hybrid' and elapsed >= self.trajectory.duration:
                    self.trajectory = None
                    self.transition('HOLD', 'Trajectory ended; hold endpoint and allow new goal')
            elif self.stage == 'LANDING':
                state = self.inputs['state'][0]
                if state.mode == 'AUTO.LAND':
                    self.landing_acknowledged = True
                    if not state.armed and self.inputs['extended'][0].landed_state == ExtendedState.LANDED_STATE_ON_GROUND:
                        self.transition('LANDED', 'Landing complete; ready for ground handover and another explicit takeoff')
                elif self.landing_settler is not None:
                    velocity_input = self.inputs.get('velocity')
                    fresh = bool(velocity_input and time.monotonic() - velocity_input[1] < 1.0
                                 and -0.05 <= (rospy.Time.now() - velocity_input[0].header.stamp).to_sec() < 0.5)
                    measured = vector(velocity_input[0].twist.linear) if velocity_input else np.full(3, np.nan)
                    try:
                        _, attitude = pose(self.inputs['local'][0].pose)
                        tilt = math.acos(np.clip(attitude[2, 2], -1.0, 1.0))
                    except ValueError:
                        tilt = float('nan')
                    if self.landing_settler.ready(now, measured, tilt, fresh):
                        if self.landing_settler.timed_out:
                            rospy.logwarn('Landing settle timed out; proceed with native AUTO.LAND instead of delaying descent indefinitely')
                        self.landing_settler = None
                        self.stage_started = now
                        self.reason = 'Settling finished; requesting AUTO.LAND'
                elif self.landing_acknowledged:
                    self.transition('RELEASED', 'FCU left AUTO.LAND; do not reclaim control')
                elif now - self.stage_started > 10:
                    self.transition('FAULT', 'AUTO.LAND not acknowledged; inspect mode or use pilot override')
                else:
                    self.request(mode='AUTO.LAND')
            publish = self.stage not in ('IDLE', 'LANDED', 'RELEASED')
            if self.stage == 'LANDING' and self.inputs['state'][0].mode == 'AUTO.LAND':
                publish = False
            if publish:
                if self.stage == 'FAULT':
                    velocity[:] = 0
                local, received = self.inputs['local']
                if time.monotonic() - received <= 3 and -0.05 <= (rospy.Time.now() - local.header.stamp).to_sec() <= 1:
                    self.publish(velocity)
                else:
                    self.accept_goals = False
                    self.transition('RELEASED', 'PX4 pose stale; cease setpoints and leave native FCU failsafe')
            ready = self.accept_goals and self.stage in ('HOLD', 'TRACKING') and not self.health() and not self.conflicts
            self.ready.publish(Bool(data=bool(ready)))
            self.status.publish(String(data=self.stage + ': ' + self.reason))

    def run(self):
        previous = rospy.Time.now().to_sec()
        while not rospy.is_shutdown():
            now = rospy.Time.now().to_sec()
            delta = now - previous
            if delta < 0 or delta > 0.5:
                with self.lock:
                    if self.stage not in ('IDLE', 'LANDED', 'RELEASED'):
                        self.accept_goals = False
                        self.transition('RELEASED', 'Simulation clock reset or large time jump')
                if delta < 0:
                    previous = now
            if delta > 0:
                self.tick(min(delta, 0.1))
                previous = now
            time.sleep(0.02)


if __name__ == '__main__':
    rospy.init_node('ego_flight')
    controller = EgoFlight()
    controller.run()
