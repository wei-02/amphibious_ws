#!/usr/bin/env python3
import json
import math
import threading
import time

import rospy
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State, ExtendedState
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse

from amphibious_control.mission_core import SegmentRunner, validate_segments


class SegmentedMission:
    def __init__(self):
        if not rospy.get_param('~simulation_only', False) or not rospy.get_param('/use_sim_time', False):
            raise RuntimeError('Automatic air mission execution is currently simulation-only')
        self.lock = threading.RLock()
        with open(rospy.get_param('~mission_file'), encoding='utf-8') as handle:
            self.runner = SegmentRunner(validate_segments(yaml.safe_load(handle), rospy.get_param('~enable_air_segments', False)))
        self.inputs = {}
        self.issued_token, self.service_result = None, None
        self.worker = None
        self.near_since, self.seen_tracking = None, False
        self.goal_sequence = 1000
        self.last_clock = rospy.Time.now().to_sec()
        self.last_advance = time.monotonic()
        self.active = rospy.Publisher('/mission/active', Bool, queue_size=1)
        self.status = rospy.Publisher('/mission/status', String, queue_size=1, latch=True)
        self.ground_goal = rospy.Publisher('/ground_nav/mission_goal', PoseStamped, queue_size=1)
        self.air_goal = rospy.Publisher('/planning/goal_command', PoseStamped, queue_size=1)
        namespace = rospy.get_param('~mavros', '/iris_0/mavros').rstrip('/')
        self.subscribers = []
        for topic, kind, name in (
            ('/hybrid/status', String, 'hybrid'), ('/flight/status', String, 'flight'),
            ('/ground_nav/status', String, 'ground'), ('/flight/ready', Bool, 'ready'),
            ('/Odometry', Odometry, 'odom'), ('/ground_nav/map', OccupancyGrid, 'map'),
            (namespace + '/state', State, 'fcu'), (namespace + '/extended_state', ExtendedState, 'extended')):
            self.subscribers.append(rospy.Subscriber(topic, kind, self.receive, callback_args=name, queue_size=1))
        self.subscribers.append(rospy.Subscriber('/ground/cmd_vel_manual', TwistStamped, self.manual, queue_size=1))
        self.services = [rospy.Service('/mission/start', Trigger, self.start), rospy.Service('/mission/abort', Trigger, self.abort)]
        rospy.on_shutdown(self.shutdown)

    def receive(self, message, name):
        with self.lock:
            self.inputs[name] = (message, time.monotonic())

    def fresh(self, name, age=0.8):
        entry = self.inputs.get(name)
        if entry is None or not 0 <= time.monotonic() - entry[1] < age:
            return False
        return not hasattr(entry[0], 'header') or -0.05 <= (rospy.Time.now() - entry[0].header.stamp).to_sec() < age

    def text(self, name):
        return self.inputs[name][0].data.split(':', 1)[0] if name in self.inputs else ''

    def on_ground(self):
        return self.fresh('fcu', 2.0) and self.fresh('extended', 2.0) and self.inputs['fcu'][0].connected and not self.inputs['fcu'][0].armed and self.inputs['extended'][0].landed_state == ExtendedState.LANDED_STATE_ON_GROUND

    def map_clear(self, point):
        if not self.fresh('map', 1.5):
            return False
        message = self.inputs['map'][0]
        if message.header.frame_id != 'camera_init' or message.info.resolution <= 0:
            return False
        column = math.floor((point[0] - message.info.origin.position.x) / message.info.resolution)
        row = math.floor((point[1] - message.info.origin.position.y) / message.info.resolution)
        index = row * message.info.width + column
        return 0 <= row < message.info.height and 0 <= column < message.info.width and index < len(message.data) and message.data[index] == 0

    def start(self, request):
        with self.lock:
            if self.worker is not None and self.worker.is_alive():
                return TriggerResponse(False, 'Previous service call still pending; inspect before restart')
            if self.runner.state == 'RUNNING' or not self.on_ground() or not self.fresh('hybrid') or self.text('hybrid') != 'GROUND_IDLE':
                return TriggerResponse(False, 'Start requires fresh disarmed GROUND_IDLE and no active mission')
            if not self.fresh('odom') or self.inputs['odom'][0].header.frame_id != 'camera_init' or not self.fresh('map', 1.5):
                return TriggerResponse(False, 'Start requires fresh camera_init localization and ground map')
            if self.fresh('ground') and json.loads(self.inputs['ground'][0].data).get('state') == 'ACTIVE':
                return TriggerResponse(False, 'Cancel standalone ground navigation first')
            self.runner.start(time.monotonic())
            self.active.publish(Bool(data=True))
            self.issued_token, self.service_result = None, None
            return TriggerResponse(True, 'Mission explicitly started; no automatic restart after failure')

    def call(self, service, token):
        if self.worker is not None and self.worker.is_alive():
            raise ValueError('Previous service call still pending')
        self.service_result = None

        def worker():
            try:
                rospy.wait_for_service(service, timeout=3)
                with self.lock:
                    if self.runner.state != 'RUNNING' or self.runner.token != token:
                        return
                response = rospy.ServiceProxy(service, Trigger)()
                result = (token, response.success, response.message)
            except (rospy.ROSException, rospy.ServiceException) as error:
                result = (token, False, str(error))
            with self.lock:
                self.service_result = result
        self.worker = threading.Thread(target=worker, daemon=True)
        self.worker.start()

    def halt(self, reason):
        if self.runner.state != 'RUNNING':
            return
        self.runner.fail(reason)
        self.active.publish(Bool(data=False))
        rospy.logerr('Mission stopped: %s. Airborne vehicle is NOT assumed landed; inspect /flight/status and explicitly land.', reason)
        def stop_owned_motion():
            for service in ('/ground_nav/cancel', '/flight/hold'):
                try:
                    rospy.wait_for_service(service, timeout=1)
                    rospy.ServiceProxy(service, Trigger)()
                except (rospy.ROSException, rospy.ServiceException):
                    pass
        threading.Thread(target=stop_owned_motion, daemon=True).start()

    def abort(self, request):
        with self.lock:
            self.halt('Explicit abort; ground stopped, air hold requested, no automatic landing')
        return TriggerResponse(True, 'Abort recorded; verify FCU, use /hybrid/land if airborne')

    def manual(self, message):
        if message.header.frame_id == 'base_link' and -0.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < 0.3:
            with self.lock:
                self.halt('Manual ground input overrides mission')

    def publish_goal(self, publisher, target, token):
        if publisher.get_num_connections() == 0:
            raise ValueError('Required goal subscriber missing')
        message = PoseStamped()
        message.header.stamp, message.header.frame_id, message.header.seq = rospy.Time.now(), 'camera_init', token
        message.pose.position.x, message.pose.position.y = target[:2]
        message.pose.position.z = target[2] if len(target) == 3 else 0.0
        message.pose.orientation.w = 1.0
        publisher.publish(message)
        return message.header.stamp.to_nsec()

    def execute(self):
        segment, token = self.runner.current, self.runner.token
        kind = segment['type']
        if token != self.issued_token:
            self.near_since, self.seen_tracking = None, False
            if kind == 'ground':
                if not self.on_ground() or self.text('hybrid') != 'GROUND_IDLE':
                    return
                if not self.fresh('ground') or not json.loads(self.inputs['ground'][0].data).get('mission_ready', False):
                    return
                self.goal_sequence = self.publish_goal(self.ground_goal, segment['target'], token)
            elif kind == 'takeoff':
                destinations = [item['target'] for item in self.runner.segments[self.runner.index + 1:] if item['type'] == 'air']
                if not destinations or not self.map_clear(destinations[0]):
                    raise ValueError('Air destination lacks observed clear ground support; choose a verified demo landing zone')
                self.call('/hybrid/takeoff', token)
            elif kind == 'air':
                if self.text('hybrid') != 'AIRBORNE' or not self.fresh('ready') or not self.inputs['ready'][0].data:
                    raise ValueError('Air executor is not ready')
                self.publish_goal(self.air_goal, segment['target'], token)
            else:
                previous = self.runner.segments[self.runner.index - 1]['target']
                if not self.map_clear(previous):
                    raise ValueError('Landing zone not currently supported/clear in ground map; holding for operator')
                self.call('/hybrid/land', token)
            self.issued_token = token
            self.service_result = None
            return
        if self.service_result and self.service_result[0] == token and not self.service_result[1]:
            raise ValueError('Service rejected: ' + self.service_result[2])
        done = False
        if kind == 'ground':
            if not self.fresh('ground'):
                raise ValueError('Ground navigation feedback stale')
            result = json.loads(self.inputs['ground'][0].data)
            if result.get('goal_id') == self.goal_sequence:
                if result.get('state') in ('FAULT', 'CANCELED'):
                    raise ValueError('Ground navigation failed: ' + result.get('reason', ''))
                if result.get('state') == 'SUCCEEDED' and result.get('completion') == 'obstacle_approach':
                    raise ValueError('Ground target obstructed; safe approach reached, but mission must not use it as the exact takeoff/transition point')
                done = result.get('state') == 'SUCCEEDED' and self.on_ground() and self.text('hybrid') == 'GROUND_IDLE'
        elif kind == 'takeoff':
            done = self.service_result is not None and self.service_result[1] and self.text('hybrid') == 'AIRBORNE' and self.text('flight') == 'HOLD' and self.fresh('ready') and self.inputs['ready'][0].data
        elif kind == 'air':
            self.seen_tracking = self.seen_tracking or self.text('flight') == 'TRACKING'
            message = self.inputs['odom'][0]
            position, velocity = message.pose.pose.position, message.twist.twist.linear
            near = math.dist((position.x, position.y, position.z), segment['target']) < 0.2 and math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2) < 0.15
            if self.seen_tracking and near and self.text('flight') == 'HOLD':
                self.near_since = time.monotonic() if self.near_since is None else self.near_since
                done = time.monotonic() - self.near_since >= 1.0
            else:
                self.near_since = None
        else:
            done = self.service_result is not None and self.service_result[1] and self.on_ground() and self.text('hybrid') == 'GROUND_IDLE' and self.text('flight') == 'LANDED'
        if done:
            self.runner.advance(time.monotonic(), token)

    def shutdown(self):
        self.active.publish(Bool(data=False))

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                clock, wall = rospy.Time.now().to_sec(), time.monotonic()
                if clock != self.last_clock:
                    self.last_advance = wall
                if self.runner.state == 'RUNNING':
                    try:
                        if clock < self.last_clock or wall - self.last_advance > 0.5:
                            raise ValueError('Simulation clock reset/stopped')
                        if not all(self.fresh(name) for name in ('hybrid', 'flight', 'odom')) or not self.fresh('fcu', 2):
                            raise ValueError('Mode, FCU, or localization feedback stale')
                        if self.inputs['odom'][0].header.frame_id != 'camera_init':
                            raise ValueError('Localization frame changed')
                        if self.text('hybrid') == 'FAULT' or self.text('flight') in ('FAULT', 'RELEASED'):
                            raise ValueError('Existing mode/flight protection triggered')
                        if wall - self.runner.started > self.runner.current['timeout']:
                            raise ValueError('Segment wall-time timeout; no automatic retry')
                        self.execute()
                    except (ValueError, KeyError, TypeError) as error:
                        self.halt(str(error))
                self.last_clock = clock
                self.active.publish(Bool(data=self.runner.state == 'RUNNING'))
                self.status.publish(String(data=json.dumps(dict(state=self.runner.state, index=self.runner.index,
                    segment=self.runner.current, reason=self.runner.reason))))
            time.sleep(0.05)


if __name__ == '__main__':
    rospy.init_node('segmented_mission')
    SegmentedMission().run()
