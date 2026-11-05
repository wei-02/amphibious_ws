#!/usr/bin/env python3
import math
import threading
import time

import rospy
from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import Bool, String

from amphibious_control.ground_core import GroundGate
from amphibious_control.ground_ros import GroundFeedback
from amphibious_control.navigation_core import CommandMux


class GroundControl:
    def __init__(self):
        self.lock = threading.RLock()
        self.gate = GroundGate(**{name: float(rospy.get_param('~' + name, default)) for name, default in (
            ('max_linear', 0.3), ('max_angular', 0.5), ('acceleration', 0.5),
            ('angular_acceleration', 1.0), ('command_timeout', 0.3))})
        self.mux = CommandMux()
        self.source = rospy.Publisher('/ground/control_source', String, queue_size=1)
        self.permission = (False, 0.0)
        self.brake_permission = (False, 0.0)
        self.feedback = GroundFeedback(rospy.get_param('~mavros', '/iris_0/mavros').rstrip('/'), False)
        self.output = rospy.Publisher('/ground/cmd_vel', Twist, queue_size=1)
        self.enabled = rospy.Publisher('/ground/drive_enabled', Bool, queue_size=1)
        self.subscribers = [
            rospy.Subscriber('/hybrid/ground_brake', Bool, self.brake, queue_size=1),
            rospy.Subscriber('/hybrid/ground_allowed', Bool, self.allow, queue_size=1),
            rospy.Subscriber('/ground/cmd_vel_manual', TwistStamped, self.command, callback_args='manual', queue_size=1),
            rospy.Subscriber('/ground/cmd_vel_auto', TwistStamped, self.command, callback_args='auto', queue_size=1),
            rospy.Subscriber('/ground/auto_enabled', Bool, self.auto_permission, queue_size=1),
        ]
        rospy.on_shutdown(self.stop)

    def brake(self, message):
        with self.lock:
            self.brake_permission = (message.data, time.monotonic())

    def allow(self, message):
        with self.lock:
            self.permission = (message.data, time.monotonic())
            if not message.data:
                self.gate.step(time.monotonic(), rospy.Time.now().to_sec(), False)

    def auto_permission(self, message):
        with self.lock:
            self.mux.auto_permission = (message.data, time.monotonic())
            if not message.data:
                self.mux.commands.pop('auto', None)

    def command(self, message, source):
        with self.lock:
            velocity = message.twist
            unused = (velocity.linear.y, velocity.linear.z, velocity.angular.x, velocity.angular.y)
            if message.header.frame_id != 'base_link' or not all(math.isfinite(value) and abs(value) < 1e-9 for value in unused):
                self.mux.commands.pop(source, None)
                return
            if -0.05 <= (rospy.Time.now() - message.header.stamp).to_sec() <= self.gate.timeout:
                self.mux.receive(source, time.monotonic(), message.header.stamp.to_sec(), velocity.linear.x, velocity.angular.z)

    def stop(self):
        self.output.publish(Twist())
        self.enabled.publish(Bool(data=False))

    def run(self):
        while not rospy.is_shutdown():
            now = time.monotonic()
            feedback = self.feedback.snapshot(now)
            with self.lock:
                allowed = self.permission[0] and now - self.permission[1] < 0.5 and feedback['fresh'] and feedback['grounded'] and not feedback['armed']
                command, source = self.mux.select(now, rospy.Time.now().to_sec())
                if command is not None:
                    self.gate.receive(*command)
                else:
                    self.gate.command = None
                if not allowed:
                    self.mux.commands.clear()
                self.source.publish(String(data=source if allowed else 'inhibited'))
                linear, angular = self.gate.step(now, rospy.Time.now().to_sec(), allowed)
                output = Twist()
                output.linear.x, output.angular.z = linear, angular
                self.output.publish(output)
                brake = (self.brake_permission[0] and now - self.brake_permission[1] < 0.5
                         and feedback['fresh'] and feedback['grounded'] and not feedback['armed'])
                self.enabled.publish(Bool(data=self.gate.enabled or brake))
            time.sleep(0.05)


if __name__ == '__main__':
    rospy.init_node('ground_control')
    GroundControl().run()
