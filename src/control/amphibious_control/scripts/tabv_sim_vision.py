#!/usr/bin/env python3
import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

from amphibious_control.flight_core import rotation


class SimulationVision:
    def __init__(self):
        if (not rospy.get_param('~simulation_only', False) or not rospy.get_param('/use_sim_time', False)
                or rospy.get_param('/tabv_sim_localization/pose_source', '') != 'gazebo_sim'):
            raise RuntimeError('Truth vision feed requires the explicit shared Gazebo simulation localization')
        with open(rospy.get_param('~mounts'), encoding='utf-8') as source:
            mount = yaml.safe_load(source)['mid360']
        self.mount = np.asarray(mount['xyz'], dtype=float)
        self.publisher = rospy.Publisher('/iris_0/mavros/vision_pose/pose', PoseStamped, queue_size=1)
        self.last_stamp = None
        self.subscriber = rospy.Subscriber('/tabv/sim_sensor_odometry', Odometry, self.receive, queue_size=1)
        rospy.logwarn('SIMULATION ONLY: feeding Gazebo base truth to PX4 external vision, not FAST-LIO')

    def receive(self, message):
        stamp = message.header.stamp.to_sec()
        if (message.header.frame_id != 'tabv_sim_world' or not -.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < .2
                or self.last_stamp is not None and stamp <= self.last_stamp):
            return
        point, orientation = message.pose.pose.position, message.pose.pose.orientation
        try:
            matrix = rotation([orientation.x, orientation.y, orientation.z, orientation.w])
        except ValueError:
            return
        position = np.array([point.x, point.y, point.z]) - matrix @ self.mount + np.array([0.0, 0.0, self.mount[2]])
        if not np.isfinite(position).all():
            return
        output = PoseStamped()
        output.header.stamp, output.header.frame_id = message.header.stamp, 'tabv_map'
        output.pose.position.x, output.pose.position.y, output.pose.position.z = position
        output.pose.orientation = orientation
        self.publisher.publish(output)
        self.last_stamp = stamp


if __name__ == '__main__':
    rospy.init_node('tabv_sim_vision')
    SimulationVision()
    rospy.spin()
