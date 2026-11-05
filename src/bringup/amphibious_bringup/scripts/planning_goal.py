#!/usr/bin/env python3
import copy
import math

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool


class PlanningGoal:
    def __init__(self):
        self.frame = rospy.get_param('~frame', 'camera_init')
        self.height = rospy.get_param('~goal_height', 1.0)
        self.max_age = rospy.get_param('~max_input_age', 2.0)
        self.lower = rospy.get_param('~map_min', [-15.0, -15.0, -1.0])
        self.upper = rospy.get_param('~map_max', [15.0, 15.0, 5.0])
        self.odom_stamp = None
        self.cloud_stamp = None
        self.require_flight_ready = rospy.get_param('~require_flight_ready', False)
        self.flight_ready = False
        self.flight_received = 0.0
        self.publisher = rospy.Publisher('/planning/goal', PoseStamped, queue_size=1)
        self.subscribers = [
            rospy.Subscriber('/Odometry', Odometry, self.odometry, queue_size=1),
            rospy.Subscriber('/cloud_registered', PointCloud2, self.cloud, queue_size=1),
            rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.rviz_goal, queue_size=1),
            rospy.Subscriber('/planning/goal_command', PoseStamped, self.command_goal, queue_size=1),
            rospy.Subscriber('/flight/ready', Bool, self.ready, queue_size=1),
        ]

    def ready(self, message):
        self.flight_ready = message.data
        self.flight_received = rospy.get_time()

    def odometry(self, message):
        position = message.pose.pose.position
        valid = message.header.frame_id == self.frame and all(
            math.isfinite(value) and lower < value < upper
            for value, lower, upper in zip((position.x, position.y, position.z), self.lower, self.upper))
        self.odom_stamp = message.header.stamp if valid else None

    def cloud(self, message):
        valid = message.header.frame_id == self.frame and message.width * message.height > 0
        self.cloud_stamp = message.header.stamp if valid else None

    def rviz_goal(self, message):
        self.forward(message, self.height)

    def command_goal(self, message):
        self.forward(message, message.pose.position.z)

    def forward(self, message, height):
        if self.require_flight_ready and (not self.flight_ready or not 0 <= rospy.get_time() - self.flight_received < 0.5):
            rospy.logwarn('拒绝目标：执行器尚未起飞就绪，或处于暂停/故障状态。')
            return
        if message.header.frame_id != self.frame:
            rospy.logwarn('目标坐标系必须为 %s，不执行坐标系重命名或隐式变换。', self.frame)
            return
        now = rospy.Time.now()
        for stamp in (self.odom_stamp, self.cloud_stamp):
            if stamp is None or not 0.0 <= (now - stamp).to_sec() <= self.max_age:
                rospy.logwarn('拒绝目标：定位或点云缺失、坐标系不匹配，或数据已超时。')
                return
        coordinates = (message.pose.position.x, message.pose.position.y, height)
        if not all(math.isfinite(value) and lower < value < upper
                   for value, lower, upper in zip(coordinates, self.lower, self.upper)):
            rospy.logwarn('拒绝目标：坐标不是有限数值或超出配置地图边界。')
            return
        if self.publisher.get_num_connections() == 0:
            rospy.logwarn('拒绝目标：EGO 尚未订阅规划目标。')
            return
        target = copy.deepcopy(message)
        target.header.stamp = now
        target.pose.position.z = height
        target.pose.orientation.x = 0.0
        target.pose.orientation.y = 0.0
        target.pose.orientation.z = 0.0
        target.pose.orientation.w = 1.0
        self.publisher.publish(target)
        rospy.loginfo('规划目标：%s，坐标系 %s；执行门控=%s。', coordinates, self.frame, self.require_flight_ready)


if __name__ == '__main__':
    rospy.init_node('planning_goal')
    node = PlanningGoal()
    rospy.spin()
