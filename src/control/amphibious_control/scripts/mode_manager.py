#!/usr/bin/env python3
import threading
import time

import rospy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse

from amphibious_control.ground_core import ModeMachine
from amphibious_control.ground_ros import GroundFeedback


class ModeManager:
    def __init__(self):
        self.lock = threading.RLock()
        self.machine = ModeMachine(**{name: rospy.get_param('~' + name, default) for name, default in (
            ('flight_available', True), ('stationary_duration', 1.0), ('stopping_timeout', 10.0),
            ('takeoff_timeout', 45.0), ('landing_timeout', 90.0))})
        self.pose_refresh_delay = float(rospy.get_param('~pose_refresh_delay', 0.5))
        if not 0.0 <= self.pose_refresh_delay <= 2.0:
            raise ValueError('pose_refresh_delay must be between 0 and 2 seconds')
        self.pose_settle_timeout = float(rospy.get_param('~pose_settle_timeout', 0.0))
        if not 0.0 <= self.pose_settle_timeout <= 15.0:
            raise ValueError('pose_settle_timeout must be between 0 and 15 seconds')
        self.feedback = GroundFeedback(rospy.get_param('~mavros', '/iris_0/mavros').rstrip('/'), self.machine.flight_available)
        self.pending = None
        self.busy = False
        self.landing_brake = rospy.Publisher('/ground/landing_brake', Bool, queue_size=1)
        self.brake = rospy.Publisher('/hybrid/ground_brake', Bool, queue_size=1)
        self.ground = rospy.Publisher('/hybrid/ground_allowed', Bool, queue_size=1)
        self.flight = rospy.Publisher('/hybrid/takeoff_allowed', Bool, queue_size=1)
        self.status = rospy.Publisher('/hybrid/status', String, queue_size=1, latch=True)
        self.services = [rospy.Service('/hybrid/' + name, Trigger, callback) for name, callback in (
            ('takeoff', self.takeoff), ('land', self.land), ('reset_ground', self.reset))]
        rospy.on_shutdown(self.stop)
        self.stop()

    def stop(self):
        self.landing_brake.publish(Bool(data=False))
        self.brake.publish(Bool(data=False))
        self.ground.publish(Bool(data=False))
        self.flight.publish(Bool(data=False))

    def takeoff(self, request):
        with self.lock:
            if self.busy:
                return TriggerResponse(False, 'A flight service request is still in progress')
            return TriggerResponse(*self.machine.request_takeoff(time.monotonic()))

    def land(self, request):
        with self.lock:
            if self.busy:
                return TriggerResponse(False, 'A flight service request is still in progress')
            accepted, reason = self.machine.request_land(time.monotonic())
            if accepted:
                self.pending = 'land'
            return TriggerResponse(accepted, reason)

    def reset(self, request):
        with self.lock:
            if self.busy:
                return TriggerResponse(False, 'Wait for the outstanding flight request')
            return TriggerResponse(*self.machine.reset_ground(self.feedback.snapshot(time.monotonic()), time.monotonic()))

    def dispatch(self, action):
        self.busy = True

        def worker():
            try:
                time.sleep(0.2)
                names = ('prepare', 'takeoff') if action == 'takeoff' else ('land',)
                expected = 'TAKING_OFF' if action == 'takeoff' else 'LANDING'
                for name in names:
                    rospy.wait_for_service('/flight/' + name, timeout=5.0)
                    with self.lock:
                        if self.machine.state != expected:
                            return
                    request = rospy.ServiceProxy('/flight/' + name, Trigger)
                    deadline = time.monotonic() + self.pose_settle_timeout
                    response = request()
                    while (name == 'takeoff' and not response.success and time.monotonic() < deadline
                           and response.message.startswith(('Position is not stationary:', 'Need at least one second'))):
                        with self.lock:
                            observation = self.feedback.snapshot(time.monotonic())
                            if (self.machine.state != expected or not observation['fresh']
                                    or observation['armed'] or not observation['grounded'] or not observation['stationary']):
                                raise RuntimeError('Stationary pose wait lost disarmed ground readiness')
                        rospy.logwarn_throttle(1.0, 'Waiting for pre-arm pose convergence: %s', response.message)
                        time.sleep(.25)
                        with self.lock:
                            if self.machine.state != expected:
                                return
                            response = request()
                    if not response.success:
                        raise RuntimeError(name + ': ' + response.message)
                    if name == 'prepare':
                        time.sleep(self.pose_refresh_delay)
            except Exception as error:
                with self.lock:
                    self.machine.fault('Flight request failed: ' + str(error), time.monotonic())
                rospy.logerr('Hybrid flight request failed: %s', error)
            finally:
                with self.lock:
                    self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def run(self):
        previous = None
        while not rospy.is_shutdown():
            with self.lock:
                observation = self.feedback.snapshot(time.monotonic())
                action = self.machine.tick(observation, time.monotonic())
                brake = (observation['fresh'] and observation['grounded'] and not observation['armed']
                         and self.machine.state in ('INITIALIZING', 'GROUND_IDLE', 'GROUND_DRIVING', 'STOPPING', 'TAKING_OFF', 'LANDING', 'FAULT'))
                self.landing_brake.publish(Bool(data=observation['fresh'] and self.machine.state in ('LANDING', 'FAULT')
                                                    and observation.get('fcu_mode') == 'AUTO.LAND'))
                self.brake.publish(Bool(data=brake))
                self.ground.publish(Bool(data=self.machine.ground_allowed))
                self.flight.publish(Bool(data=self.machine.takeoff_allowed))
                self.status.publish(String(data=self.machine.state + ': ' + self.machine.reason))
                if self.machine.state != previous:
                    rospy.loginfo('Hybrid %s: %s', self.machine.state, self.machine.reason)
                    previous = self.machine.state
                action = action or self.pending
                self.pending = None
                if action and not self.busy:
                    self.dispatch(action)
            time.sleep(0.05)


if __name__ == '__main__':
    rospy.init_node('mode_manager')
    ModeManager().run()
