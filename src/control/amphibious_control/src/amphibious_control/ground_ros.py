import math
import threading
import time

import rospy
from mavros_msgs.msg import ExtendedState, State
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from amphibious_control.ground_core import StationarityWindow


class GroundFeedback:
    def __init__(self, namespace, flight_available, maximum_age=3.0):
        self.lock = threading.RLock()
        self.inputs = {}
        self.stationarity = StationarityWindow()
        self.flight_available = flight_available
        self.maximum_age = maximum_age
        self.last_stamp = None
        self.clock_advanced = 0.0
        self.clock_reset = False
        self.subscribers = [
            rospy.Subscriber(namespace + '/state', State, self.receive, callback_args='state', queue_size=1),
            rospy.Subscriber(namespace + '/extended_state', ExtendedState, self.receive, callback_args='extended', queue_size=1),
            rospy.Subscriber('/ground/odom', Odometry, self.receive, callback_args='ground', queue_size=1),
        ]
        if flight_available:
            self.subscribers.append(rospy.Subscriber('/flight/status', String, self.receive, callback_args='flight', queue_size=1))

    def receive(self, message, name):
        with self.lock:
            self.inputs[name] = (message, time.monotonic())
            if name == 'ground':
                velocity = message.twist.twist
                self.stationarity.update(message.header.stamp.to_sec(),
                                         (velocity.linear.x, velocity.linear.y, velocity.linear.z),
                                         (velocity.angular.x, velocity.angular.y, velocity.angular.z))

    def snapshot(self, now):
        stamp = rospy.Time.now().to_sec()
        with self.lock:
            if self.last_stamp is not None and stamp < self.last_stamp:
                self.clock_reset = True
            if self.last_stamp != stamp:
                self.clock_advanced = now
                self.last_stamp = stamp
            fresh = stamp > 0 and now - self.clock_advanced < 0.5
            names = ('state', 'extended', 'ground', 'flight') if self.flight_available else ('state', 'extended', 'ground')
            for name in names:
                if name not in self.inputs or now - self.inputs[name][1] > self.maximum_age:
                    fresh = False
                elif hasattr(self.inputs[name][0], 'header'):
                    age = stamp - self.inputs[name][0].header.stamp.to_sec()
                    if not -0.05 <= age <= self.maximum_age:
                        fresh = False
            state = self.inputs.get('state', (State(),))[0]
            extended = self.inputs.get('extended', (ExtendedState(),))[0]
            ground = self.inputs.get('ground', (Odometry(),))[0]
            velocity = ground.twist.twist
            linear = [velocity.linear.x, velocity.linear.y, velocity.linear.z]
            angular = [velocity.angular.x, velocity.angular.y, velocity.angular.z]
            finite = all(math.isfinite(value) for value in linear + angular)
            stationary = finite and self.stationarity.stationary()
            return {
                'motion_time': stamp,
                'fresh': fresh and finite and state.connected and not self.clock_reset,
                'armed': state.armed,
                'fcu_mode': state.mode,
                'grounded': extended.landed_state == ExtendedState.LANDED_STATE_ON_GROUND,
                'stationary': stationary,
                'stationary_detail': self.stationarity.describe(),
                'flight': self.inputs['flight'][0].data.split(':', 1)[0] if 'flight' in self.inputs else 'IDLE',
            }
