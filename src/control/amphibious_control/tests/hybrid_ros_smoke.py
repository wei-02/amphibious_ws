#!/usr/bin/env python3
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
import unittest

os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11339'
os.environ['ROS_HOSTNAME'] = '127.0.0.1'
os.environ.pop('ROS_IP', None)

import rospy
from geometry_msgs.msg import Twist, TwistStamped
from mavros_msgs.msg import ExtendedState, State
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse


class HybridSmoke(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.processes = []
        cls.handles = []
        cls.log_root = Path('/home/uav1/amphibious_ws/logs/hybrid_mock_validation')
        cls.log_root.mkdir(parents=True, exist_ok=True)
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 11339))
        cls.master = cls.start(['roscore', '-p', '11339'], 'master')
        import rosgraph
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            try:
                rosgraph.Master('/hybrid_smoke').getPid()
                break
            except Exception:
                time.sleep(0.1)
        rospy.init_node('hybrid_smoke', disable_signals=True)
        rospy.set_param('/use_sim_time', False)
        cls.guard = threading.RLock()
        cls.alive = True
        cls.stage, cls.armed, cls.grounded = 'IDLE', False, True
        cls.ground_allowed = False
        cls.takeoff_allowed = False
        cls.enabled = False
        cls.output = (0.0, 0.0)
        cls.mode = ''
        cls.calls = []
        cls.overlap = False
        cls.publishers = {
            'state': rospy.Publisher('/iris_0/mavros/state', State, queue_size=1),
            'extended': rospy.Publisher('/iris_0/mavros/extended_state', ExtendedState, queue_size=1),
            'ground': rospy.Publisher('/ground/odom', Odometry, queue_size=1),
            'flight': rospy.Publisher('/flight/status', String, queue_size=1),
            'manual': rospy.Publisher('/ground/cmd_vel_manual', TwistStamped, queue_size=1),
        }
        cls.subscribers = [
            rospy.Subscriber('/ground/cmd_vel', Twist, cls.receive_output),
            rospy.Subscriber('/hybrid/ground_allowed', Bool, cls.receive_ground),
            rospy.Subscriber('/hybrid/takeoff_allowed', Bool, cls.receive_flight),
            rospy.Subscriber('/ground/drive_enabled', Bool, cls.receive_enabled),
            rospy.Subscriber('/hybrid/status', String, cls.receive_mode),
        ]
        cls.services = [rospy.Service('/flight/' + name, Trigger, cls.flight_service(name))
                        for name in ('prepare', 'takeoff', 'land')]
        cls.thread = threading.Thread(target=cls.feedback, daemon=True)
        cls.thread.start()
        scripts = Path(__file__).resolve().parents[1] / 'scripts'
        cls.gateway = cls.start(['python3', str(scripts / 'ground_control.py')], 'gateway')
        cls.manager = cls.start(['python3', str(scripts / 'mode_manager.py')], 'manager')

    @classmethod
    def start(cls, command, name):
        handle = (cls.log_root / (name + '.log')).open('w')
        cls.handles.append(handle)
        process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
        cls.processes.append(process)
        return process

    @classmethod
    def receive_output(cls, message):
        with cls.guard:
            cls.output = (message.linear.x, message.angular.z)

    @classmethod
    def receive_ground(cls, message):
        cls.ground_allowed = message.data

    @classmethod
    def receive_flight(cls, message):
        cls.takeoff_allowed = message.data

    @classmethod
    def receive_enabled(cls, message):
        cls.enabled = message.data

    @classmethod
    def receive_mode(cls, message):
        cls.mode = message.data

    @classmethod
    def flight_service(cls, name):
        def callback(request):
            with cls.guard:
                cls.calls.append(name)
                if name == 'takeoff':
                    if cls.ground_allowed or not cls.takeoff_allowed or any(abs(value) > 1e-6 for value in cls.output):
                        return TriggerResponse(False, 'Unsafe mocked takeoff handover')
                    cls.stage, cls.armed, cls.grounded = 'HOLD', True, False
                elif name == 'land':
                    cls.stage, cls.armed, cls.grounded = 'LANDED', False, True
                return TriggerResponse(True, 'MOCK ONLY: no FCU connection or arming service exists')
        return callback

    @classmethod
    def feedback(cls):
        while cls.alive and not rospy.is_shutdown():
            stamp = rospy.Time.now()
            with cls.guard:
                state = State()
                state.header.stamp = stamp
                state.connected, state.armed = True, cls.armed
                extended = ExtendedState()
                extended.header.stamp = stamp
                extended.landed_state = ExtendedState.LANDED_STATE_ON_GROUND if cls.grounded else ExtendedState.LANDED_STATE_IN_AIR
                ground = Odometry()
                ground.header.stamp = stamp
                ground.twist.twist.linear.x, ground.twist.twist.angular.z = cls.output
                cls.publishers['state'].publish(state)
                cls.publishers['extended'].publish(extended)
                cls.publishers['ground'].publish(ground)
                cls.publishers['flight'].publish(String(data=cls.stage + ': mocked executor'))
                if cls.ground_allowed and cls.takeoff_allowed:
                    cls.overlap = True
            time.sleep(0.04)

    def wait_for(self, condition, timeout=10):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(0.05)
        self.fail('Timed out; mode=' + self.mode + ', output=' + str(self.output))

    def drive(self, duration=0.5):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            message = TwistStamped()
            message.header.stamp = rospy.Time.now()
            message.header.frame_id = 'base_link'
            message.twist.linear.x = 0.2
            self.publishers['manual'].publish(message)
            time.sleep(0.05)

    def test_ground_air_ground_and_lease_expiry(self):
        self.wait_for(lambda: self.ground_allowed)
        self.assertFalse(self.takeoff_allowed)
        self.assertEqual(self.calls, [])
        self.drive()
        self.wait_for(lambda: self.output[0] > 0.01)
        self.wait_for(lambda: self.output == (0.0, 0.0), timeout=2)
        for cycle in range(2):
            self.drive()
            response = rospy.ServiceProxy('/hybrid/takeoff', Trigger)()
            self.assertTrue(response.success, response.message)
            self.wait_for(lambda: self.mode.startswith('AIRBORNE'))
            self.assertFalse(self.ground_allowed)
            self.drive()
            self.assertEqual(self.output, (0.0, 0.0))
            self.assertFalse(self.enabled)
            response = rospy.ServiceProxy('/hybrid/land', Trigger)()
            self.assertTrue(response.success, response.message)
            self.wait_for(lambda: self.ground_allowed)
            self.assertEqual(self.output, (0.0, 0.0))
            self.assertEqual(self.calls.count('takeoff'), cycle + 1)
        self.drive()
        self.wait_for(lambda: self.output[0] > 0.01)
        os.killpg(self.manager.pid, signal.SIGTERM)
        self.wait_for(lambda: self.output == (0.0, 0.0) and not self.enabled, timeout=2)
        self.assertFalse(self.overlap)

    @classmethod
    def tearDownClass(cls):
        cls.alive = False
        rospy.signal_shutdown('mock validation complete')
        for process in reversed(cls.processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        for handle in cls.handles:
            handle.close()


if __name__ == '__main__':
    unittest.main(verbosity=2)
