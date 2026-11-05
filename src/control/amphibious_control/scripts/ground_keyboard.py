#!/usr/bin/env python3
import select
import sys
import termios
import time
import tty

import rospy
from geometry_msgs.msg import TwistStamped


def main():
    rospy.init_node('ground_keyboard')
    if not sys.stdin.isatty():
        raise RuntimeError('Run this keyboard node in an interactive terminal')
    publisher = rospy.Publisher('/ground/cmd_vel_manual', TwistStamped, queue_size=1)
    settings = termios.tcgetattr(sys.stdin)
    linear = float(rospy.get_param('~linear_speed', 0.2))
    angular = float(rospy.get_param('~angular_speed', 0.4))
    commands = {'w': (linear, 0.0), 's': (-linear, 0.0), 'a': (0.0, angular), 'd': (0.0, -angular)}
    command = (0.0, 0.0)
    received = 0.0
    print('Hold W/S: forward/reverse; A/D: turn; SPACE: stop; Q: quit. No flight keys.')
    try:
        tty.setcbreak(sys.stdin.fileno())
        while not rospy.is_shutdown():
            if select.select([sys.stdin], [], [], 0.05)[0]:
                key = sys.stdin.read(1).lower()
                if key in ('q', '\x03'):
                    break
                command = commands.get(key, (0.0, 0.0))
                received = time.monotonic()
            message = TwistStamped()
            message.header.stamp = rospy.Time.now()
            message.header.frame_id = 'base_link'
            if time.monotonic() - received < 0.25:
                message.twist.linear.x, message.twist.angular.z = command
            publisher.publish(message)
    finally:
        for _ in range(3):
            message = TwistStamped()
            message.header.stamp = rospy.Time.now()
            message.header.frame_id = 'base_link'
            publisher.publish(message)
            time.sleep(0.02)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == '__main__':
    main()
