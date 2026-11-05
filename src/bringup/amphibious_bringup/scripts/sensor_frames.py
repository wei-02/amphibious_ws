#!/usr/bin/env python3
import math
from pathlib import Path

from geometry_msgs.msg import TransformStamped
import rospy
import tf2_ros
from tf.transformations import quaternion_from_euler
import yaml


def main():
    rospy.init_node('amphibious_sensor_frames')

    # 与 SDF 渲染器共用安装外参；单位为米和弧度。
    mounts = yaml.safe_load(Path(rospy.get_param('~mounts')).read_text())
    transforms = []

    def append(parent, child, xyz, rpy):
        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        (
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z,
        ) = xyz
        rotation = quaternion_from_euler(*rpy)
        (
            transform.transform.rotation.x,
            transform.transform.rotation.y,
            transform.transform.rotation.z,
            transform.transform.rotation.w,
        ) = rotation
        transforms.append(transform)

    # 机体到传感器安装坐标系，名称保持与 iris_0 下的插件输出一致。
    append(
        'base_link', 'iris_0/mid360_link',
        mounts['mid360']['xyz'], mounts['mid360']['rpy'],
    )
    append(
        'base_link', 'iris_0/camera_link',
        mounts['d435i']['xyz'], mounts['d435i']['rpy'],
    )

    # 仿真相机内部偏移与 SDF 保持一致，不作为真实 D435i 标定值。
    append(
        'iris_0/camera_link', 'iris_0/camera_depth_frame',
        [0.013, 0, 0], [0, 0, 0],
    )
    # 相机光学坐标系为 x 向右、y 向下、z 向前。
    append(
        'iris_0/camera_depth_frame', 'iris_0/camera_depth_optical_frame',
        [0, 0, 0], [-math.pi / 2, 0, -math.pi / 2],
    )

    # 彩色相机同样保留安装偏移和独立光学坐标系。
    append(
        'iris_0/camera_link', 'iris_0/camera_color_frame',
        [0.013, -0.015, 0], [0, 0, 0],
    )
    append(
        'iris_0/camera_color_frame', 'iris_0/camera_color_optical_frame',
        [0, 0, 0], [-math.pi / 2, 0, -math.pi / 2],
    )
    append(
        'iris_0/camera_link', 'iris_0/camera_imu_optical_frame',
        [0, 0, 0], [-math.pi / 2, 0, -math.pi / 2],
    )

    # 一次发布整组静态变换，并保持节点存活供后续订阅者获取。
    broadcaster = tf2_ros.StaticTransformBroadcaster()
    broadcaster.sendTransform(transforms)
    rospy.spin()


if __name__ == '__main__':
    main()
