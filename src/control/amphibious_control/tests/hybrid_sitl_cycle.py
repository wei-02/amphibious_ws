#!/usr/bin/env python3
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import rospy
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import GetJointProperties
from geometry_msgs.msg import TwistStamped, PoseStamped
from mavros_msgs.msg import ExtendedState, State, PositionTarget, AttitudeTarget
from mavros_msgs.srv import SetMode
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class SitlCycle:
    def __init__(self, directory):
        self.directory = directory
        self.lock = threading.RLock()
        self.latest = {}
        self.events = []
        self.samples = []
        self.estimates = []
        self.setpoints = []
        self.attitude_targets = []
        self.rotor_rates = []
        self.brake_feedback = []
        self.collect_rotors = True
        threading.Thread(target=self.rotors, daemon=True).start()
        self.stages = {}
        self.start = time.monotonic()
        self.publisher = rospy.Publisher('/ground/cmd_vel_manual', TwistStamped, queue_size=1)
        self.subscribers = []
        for topic, kind, name in (
            ('/hybrid/status', String, 'hybrid'), ('/flight/status', String, 'flight'),
            ('/iris_0/mavros/state', State, 'fcu'), ('/iris_0/mavros/extended_state', ExtendedState, 'extended'),
            ('/ground/odom', Odometry, 'ground'), ('/Odometry', Odometry, 'lio'),
            ('/iris_0/mavros/local_position/pose', PoseStamped, 'local'),
            ('/iris_0/mavros/setpoint_raw/local', PositionTarget, 'setpoint'),
            ('/iris_0/mavros/setpoint_raw/target_attitude', AttitudeTarget, 'attitude'),
            ('/ground/drive_enabled', Bool, 'drive'),
            ('/ground/landing_brake_active', Bool, 'landing_brake'),
            ('/ground/wheel_contact', Bool, 'contact'), ('/gazebo/model_states', ModelStates, 'truth')):
            self.subscribers.append(rospy.Subscriber(topic, kind, self.receive, callback_args=name, queue_size=1))

    def rotors(self):
        try:
            rospy.wait_for_service('/gazebo/get_joint_properties', timeout=30)
            service = rospy.ServiceProxy('/gazebo/get_joint_properties', GetJointProperties)
            while self.collect_rotors and not rospy.is_shutdown():
                row = [rospy.Time.now().to_sec()]
                for name in ('front_right_joint', 'back_left_joint', 'front_left_joint', 'back_right_joint'):
                    response = service('iris_0::' + name)
                    row.append(response.rate[0] if response.success and response.rate else float('nan'))
                self.rotor_rates.append(row)
                time.sleep(0.25)
        except Exception as error:
            self.event('Rotor diagnostics ended: ' + str(error))

    def event(self, text):
        record = dict(wall=round(time.monotonic() - self.start, 3), sim=rospy.Time.now().to_sec(), text=text)
        self.events.append(record)
        print(json.dumps(record), flush=True)

    def receive(self, message, name):
        with self.lock:
            self.latest[name] = (message, time.monotonic())
            if name in ('hybrid', 'flight') and self.stages.get(name) != message.data:
                self.stages[name] = message.data
                self.event(name + ' ' + message.data)
            if name in ('landing_brake', 'contact'):
                self.brake_feedback.append([name, rospy.Time.now().to_sec(), int(message.data)])
            if name in ('lio', 'local'):
                pose = message.pose if name == 'local' else message.pose.pose
                position, quaternion = pose.position, pose.orientation
                self.estimates.append([name, message.header.stamp.to_sec(), position.x, position.y, position.z,
                                       quaternion.x, quaternion.y, quaternion.z, quaternion.w])
            elif name == 'setpoint':
                self.setpoints.append([message.header.stamp.to_sec(), message.position.x, message.position.y, message.position.z, message.velocity.z])
            elif name == 'attitude':
                self.attitude_targets.append([message.header.stamp.to_sec(), message.thrust])
            if name == 'ground':
                pose = message.pose.pose.position
                velocity = message.twist.twist
                self.samples.append([rospy.Time.now().to_sec(), pose.x, pose.y, pose.z,
                                     velocity.linear.x, velocity.linear.y, velocity.linear.z,
                                     velocity.angular.x, velocity.angular.y, velocity.angular.z])

    def value(self, name):
        with self.lock:
            entry = self.latest.get(name)
            return entry[0] if entry and time.monotonic() - entry[1] < 5 else None

    def text(self, name):
        message = self.value(name)
        return message.data.split(':', 1)[0] if message else ''

    def wait(self, predicate, timeout, label, fail_on_fault=True):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if fail_on_fault and (self.text('hybrid') == 'FAULT' or self.text('flight') in ('FAULT', 'RELEASED')):
                raise RuntimeError(label + ': ' + str(self.stages))
            if predicate():
                self.event('PASS ' + label)
                return
            time.sleep(0.05)
        raise RuntimeError('Timeout: ' + label + ': ' + str(self.stages))

    def call(self, name):
        rospy.wait_for_service(name, timeout=5)
        response = rospy.ServiceProxy(name, Trigger)()
        self.event(name + ': ' + str(response))
        if not response.success:
            raise RuntimeError(name + ' rejected: ' + response.message)

    def safe_land(self):
        state = self.value('fcu')
        if not state or not state.armed:
            return
        self.event('Safety landing requested after test failure')
        try:
            self.call('/hybrid/land')
        except Exception as error:
            self.event('Hybrid landing unavailable: ' + str(error))
            try:
                rospy.ServiceProxy('/iris_0/mavros/set_mode', SetMode)(base_mode=0, custom_mode='AUTO.LAND')
            except Exception as fallback_error:
                self.event('AUTO.LAND request failed: ' + str(fallback_error))
        self.wait(lambda: self.value('fcu') is not None and not self.value('fcu').armed,
                  90, 'safety landing disarmed', fail_on_fault=False)

    def execute(self, cycles):
        self.wait(lambda: rospy.get_param('/use_sim_time', False) and self.value('truth') is not None, 60, 'Gazebo SITL graph')
        self.wait(lambda: self.text('hybrid') == 'GROUND_IDLE', 60, 'initial ground ready')
        self.wait(lambda: self.value('lio') is not None and rospy.Time.now().to_sec() > 20, 90, 'LIO initialized')
        for cycle in range(cycles):
            self.event('CYCLE %d start' % (cycle + 1))
            self.call('/hybrid/takeoff')
            self.wait(lambda: self.text('hybrid') == 'AIRBORNE' and self.text('flight') == 'HOLD',
                      90, 'airborne hold')
            drive = self.value('drive')
            if drive is None or drive.data:
                raise RuntimeError('Ground drive was not disabled in the air')
            self.event('PASS ground drive inhibited airborne')
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                if self.text('flight') != 'HOLD':
                    raise RuntimeError('Flight did not remain in HOLD')
                time.sleep(0.1)
            self.call('/hybrid/land')
            self.wait(lambda: self.text('hybrid') == 'GROUND_IDLE' and self.value('fcu') is not None
                      and not self.value('fcu').armed, 120, 'landed disarmed ground handover')
            self.event('CYCLE %d complete' % (cycle + 1))
        before = self.value('ground').pose.pose.position
        origin = (before.x, before.y)
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            message = TwistStamped()
            message.header.stamp = rospy.Time.now()
            message.header.frame_id = 'base_link'
            message.twist.linear.x = 0.1
            self.publisher.publish(message)
            time.sleep(0.05)
        self.wait(lambda: self.text('hybrid') == 'GROUND_IDLE', 20, 'post-landing deadman stop')
        after = self.value('ground').pose.pose.position
        distance = math.hypot(after.x - origin[0], after.y - origin[1])
        if distance < 0.01:
            raise RuntimeError('Post-landing ground motion was not confirmed')
        self.event('PASS post-landing ground displacement %.3f m' % distance)

    def save(self, result):
        (self.directory / 'result.json').write_text(json.dumps(dict(result=result, events=self.events,
                  final_states=self.stages), ensure_ascii=False, indent=2))
        self.collect_rotors = False
        for name, rows in (('brake_feedback', self.brake_feedback), ('rotor_rates', self.rotor_rates), ('estimates', self.estimates), ('setpoints', self.setpoints), ('attitude_targets', self.attitude_targets)):
            (self.directory / (name + '.csv')).write_text('\n'.join(','.join(str(value) for value in row) for row in rows))
        (self.directory / 'ground_samples.csv').write_text('\n'.join(','.join(str(value) for value in row)
                                                                  for row in self.samples))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--execute-sitl', action='store_true')
    parser.add_argument('--cycles', type=int, default=1)
    parser.add_argument('--height', type=float, default=1.0)
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    if not args.execute_sitl or args.cycles < 1:
        parser.error('Explicit --execute-sitl and positive --cycles required; never run on hardware')
    for process_name in ('gzserver', 'px4'):
        if subprocess.run(['pgrep', '-x', process_name], stdout=subprocess.DEVNULL).returncode == 0:
            parser.error('Existing ' + process_name + ' found; stop the previous simulation before this test')
    directory = Path('/home/uav1/amphibious_ws/logs') / ('hybrid_cycle_' + time.strftime('%Y%m%d_%H%M%S'))
    directory.mkdir(parents=True)
    log = (directory / 'roslaunch.log').open('w')
    display = Path('/tmp/hybrid_test_display.json')
    if display.exists():
        os.environ.update(json.loads(display.read_text()))
    launch = subprocess.Popen(['roslaunch', 'amphibious_bringup', 'hybrid_sim.launch', 'gui:=' + str(not args.headless).lower(), 'takeoff_height:=' + str(args.height)],
                              stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    controller = None
    try:
        import rosgraph
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            try:
                rosgraph.Master('/hybrid_cycle').getPid()
                break
            except Exception:
                time.sleep(0.2)
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            try:
                if rosgraph.Master('/hybrid_cycle').getParam('/use_sim_time'):
                    break
            except Exception:
                pass
            time.sleep(0.1)
        rospy.init_node('hybrid_cycle_test', disable_signals=True)
        controller = SitlCycle(directory)
        controller.execute(args.cycles)
        controller.save('PASS')
    except Exception as error:
        if controller:
            controller.event('FAIL ' + str(error))
            try:
                controller.safe_land()
            except Exception as landing_error:
                controller.event('Safety landing incomplete: ' + str(landing_error))
            controller.save('FAIL: ' + str(error))
        raise
    finally:
        if controller and controller.value('fcu') is not None and controller.value('fcu').armed:
            print('Vehicle remains armed in SITL: leave roslaunch alive for operator inspection', flush=True)
        else:
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                try:
                    launch.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGTERM)
            log.close()
        print('RESULT_DIRECTORY=' + str(directory), flush=True)


if __name__ == '__main__':
    main()
