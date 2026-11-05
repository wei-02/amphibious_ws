#!/usr/bin/env python3
import bisect
import math
import threading
import time
from collections import deque

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State
from std_msgs.msg import Bool
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Header
from tf.transformations import quaternion_slerp

from amphibious_control.flight_core import rotation


class SimulationLocalization:
    def __init__(self):
        if not rospy.get_param('/use_sim_time', False) or not rospy.get_param('~simulation_only', False):
            raise RuntimeError('PX4 localization bridge is explicitly simulation-only')
        with open(rospy.get_param('~mounts')) as handle:
            mount = yaml.safe_load(handle)['mid360']
        if any(abs(value) > 1e-6 for value in mount['rpy']):
            raise ValueError('Bridge requires the current zero-rotation lidar mount')
        self.mount = np.asarray(mount['xyz'])
        self.lock = threading.RLock()
        self.poses, self.clouds = deque(maxlen=300), deque(maxlen=8)
        self.origin = None
        self.pose_source = rospy.get_param('~pose_source', 'px4_sim')
        self.frame = rospy.get_param('~source_frame', 'tabv_sim_origin')
        if self.pose_source not in ('px4_sim', 'ground_sim', 'gazebo_sim'):
            raise ValueError('Unsupported simulation pose source')
        if self.pose_source == 'ground_sim' and self.frame != 'tabv_ground_sim_origin':
            raise ValueError('Gazebo ground pose must use its separate explicit frame')
        self.ground_clearance = float(rospy.get_param('~ground_clearance', .1652))
        if self.pose_source == 'gazebo_sim' and self.frame != 'tabv_sim_world':
            raise ValueError('Shared Gazebo truth requires explicit tabv_sim_world frame')
        self.ground_plane = bool(rospy.get_param('~ground_plane_constraint', False))
        self.ground_inputs = {}
        self.ground_base_z = None
        self.odom_pub = rospy.Publisher('/tabv/sim_sensor_odometry', Odometry, queue_size=1)
        self.cloud_pub = rospy.Publisher('/tabv/sim_registered_cloud', PointCloud2, queue_size=1)
        self.subscribers = [
            rospy.Subscriber('/iris_0/livox/points', PointCloud2, self.cloud, queue_size=2)]
        if self.pose_source in ('ground_sim', 'gazebo_sim'):
            self.subscribers.append(rospy.Subscriber('/ground/odom', Odometry, self.ground_pose, queue_size=1))
        else:
            self.subscribers.append(rospy.Subscriber('/iris_0/mavros/local_position/pose', PoseStamped, self.pose, queue_size=10))
        if self.ground_plane:
            self.subscribers.extend([
                rospy.Subscriber('/ground/wheel_contact', Bool, self.ground_feedback, callback_args='contact', queue_size=1),
                rospy.Subscriber('/iris_0/mavros/state', State, self.ground_feedback, callback_args='state', queue_size=1)])
            rospy.logwarn('Ground planar constraint: z from confirmed wheel contact, XY/attitude from PX4 simulation; not FAST-LIO')
        self.timer = rospy.Timer(rospy.Duration(.05), self.tick)
        rospy.logwarn('TABV simulation localization source=%s, frame=%s; ground_sim is GAZEBO TRUTH, not wheel encoders or FAST-LIO', self.pose_source, self.frame)

    def ground_pose(self, message):
        if message.header.frame_id != 'gazebo_world' or not -.05 <= (rospy.Time.now() - message.header.stamp).to_sec() < .3:
            return
        converted = PoseStamped(header=message.header, pose=message.pose.pose)
        self.pose(converted)

    def ground_feedback(self, message, name):
        with self.lock:
            self.ground_inputs[name] = (message, time.monotonic())

    def pose(self, message):
        point, quaternion = message.pose.position, message.pose.orientation
        position = np.array([point.x, point.y, point.z])
        values = [quaternion.x, quaternion.y, quaternion.z, quaternion.w]
        try:
            matrix = rotation(values)
        except ValueError:
            return
        if not np.isfinite(position).all():
            return
        stamp = message.header.stamp.to_sec()
        with self.lock:
            if self.poses and stamp <= self.poses[-1][0]:
                return
            if self.ground_plane:
                if (not all(name in self.ground_inputs and time.monotonic() - self.ground_inputs[name][1] < (.5 if name == 'contact' else 2.0)
                            for name in ('contact', 'state'))
                        or not self.ground_inputs['contact'][0].data
                        or not self.ground_inputs['state'][0].connected or self.ground_inputs['state'][0].armed):
                    return
                if self.ground_base_z is None:
                    self.ground_base_z = position[2]
                position[2] = self.ground_base_z
            sensor = position + matrix @ self.mount
            if self.origin is None:
                self.origin = sensor.copy()
                if getattr(self, 'pose_source', 'px4_sim') == 'gazebo_sim':
                    self.origin[2] = self.ground_clearance + self.mount[2]
            self.poses.append((stamp, position, values))
            output = Odometry(header=Header(stamp=message.header.stamp, frame_id=self.frame), child_frame_id='body')
            output.pose.pose.position.x, output.pose.pose.position.y, output.pose.pose.position.z = sensor - self.origin
            output.pose.pose.orientation = message.pose.orientation
            self.odom_pub.publish(output)

    def cloud(self, message):
        with self.lock:
            self.clouds.append(message)

    def tick(self, event):
        with self.lock:
            if len(self.poses) < 2 or self.origin is None:
                return
            while self.clouds:
                cloud = self.clouds[0]
                stamp = cloud.header.stamp.to_sec()
                if stamp > self.poses[-1][0]:
                    break
                self.clouds.popleft()
                index = bisect.bisect_left([entry[0] for entry in self.poses], stamp)
                if index == 0 or index >= len(self.poses):
                    continue
                before, after = self.poses[index - 1], self.poses[index]
                interval = after[0] - before[0]
                if interval > .2 or not -.05 <= (rospy.Time.now() - cloud.header.stamp).to_sec() < .8:
                    continue
                weight = (stamp - before[0]) / interval
                position = before[1] * (1 - weight) + after[1] * weight
                matrix = rotation(quaternion_slerp(before[2], after[2], weight))
                sensor = position + matrix @ self.mount - self.origin
                points = np.asarray(list(point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)))
                if points.ndim != 2 or points.shape[1] != 3:
                    continue
                points = points[np.isfinite(points).all(axis=1)]
                points = points[(np.linalg.norm(points, axis=1) > .3) & (np.linalg.norm(points, axis=1) < 12)]
                body_points = points + self.mount
                self_returns = ((np.abs(body_points[:, 0]) < .38) & (np.abs(body_points[:, 1]) < .34)
                                & (body_points[:, 2] > -.2) & (body_points[:, 2] < .25))
                points = points[~self_returns]
                transformed = points @ matrix.T + sensor
                self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(
                    Header(stamp=cloud.header.stamp, frame_id=self.frame), transformed))


if __name__ == '__main__':
    rospy.init_node('tabv_sim_localization')
    SimulationLocalization()
    rospy.spin()
