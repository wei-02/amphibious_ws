#!/usr/bin/env python3
import argparse
import json
import math
import time

import rospy
import tf2_ros
from mavros_msgs.msg import State
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2
from livox_ros_driver2.msg import CustomMsg


def main():
    parser = argparse.ArgumentParser(description="Read-only validation of the XTDrone sensor interfaces; never arms or controls the vehicle.")
    parser.add_argument('--timeout', type=float, default=25)
    arguments = parser.parse_args()
    rospy.init_node('check_amphibious_sensors', anonymous=True, disable_signals=True)
    topics = {
        'lidar_custom': ('/iris_0/livox/lidar', CustomMsg),
        'lidar_points': ('/iris_0/livox/points', PointCloud2),
        'lidar_imu': ('/iris_0/livox/imu', Imu),
        'rgb': ('/iris_0/camera/color/image_raw', Image),
        'depth': ('/iris_0/camera/depth/image_rect_raw', Image),
        'color_info': ('/iris_0/camera/color/camera_info', CameraInfo),
        'depth_info': ('/iris_0/camera/depth/camera_info', CameraInfo),
        'camera_imu': ('/iris_0/camera/imu', Imu),
        'fcu_imu': ('/iris_0/mavros/imu/data', Imu),
        'state': ('/iris_0/mavros/state', State),
    }
    latest = {}
    timestamps = {}

    def receive(message, key):
        latest[key] = message
        timestamps.setdefault(key, []).append(message.header.stamp.to_sec())

    subscribers = [rospy.Subscriber(topic, kind, receive, callback_args=key, queue_size=2)
                   for key, (topic, kind) in topics.items()]
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer)
    start = time.monotonic()
    while time.monotonic() - start < arguments.timeout and not rospy.is_shutdown():
        if all(len(timestamps.get(key, [])) >= 8 for key in topics):
            break
        time.sleep(0.1)
    failures = []
    report = {}
    for key, (topic, kind) in topics.items():
        message = latest.get(key)
        if message is None:
            failures.append('No messages: ' + topic)
            continue
        stamps = timestamps[key]
        rate_stamps = stamps[1:] if len(stamps) > 2 else stamps
        duration = rate_stamps[-1] - rate_stamps[0]
        report[key] = {'topic': topic, 'frame': message.header.frame_id,
                       'messages': len(stamps), 'last_stamp': stamps[-1]}
        if len(stamps) < 2 or duration <= 0:
            failures.append('No advancing timestamps: ' + topic)
        else:
            report[key]['rate_sim_hz'] = round((len(rate_stamps) - 1) / duration, 2)
        if any(later < earlier for earlier, later in zip(stamps, stamps[1:])):
            failures.append('Time moved backwards: ' + topic)
        if key in ('lidar_imu', 'camera_imu') and len(stamps) != len(set(stamps)):
            failures.append('Duplicate IMU timestamps: ' + topic)
        if kind is State:
            report[key].update(connected=message.connected, armed=message.armed)
            if not message.connected:
                failures.append('FCU disconnected')
            continue
        if not buffer.can_transform('base_link', message.header.frame_id, rospy.Time(0)):
            failures.append('No TF from base_link: ' + message.header.frame_id)
        if kind is Image:
            report[key].update(width=message.width, height=message.height,
                               encoding=message.encoding, bytes=len(message.data))
            if not message.data or message.width != 640 or message.height != 480:
                failures.append('Invalid image: ' + topic)
        if kind is PointCloud2:
            report[key]['points'] = message.width * message.height
            fields = {field.name for field in message.fields}
            if not message.data or not {'x', 'y', 'z'}.issubset(fields):
                failures.append('Invalid point cloud: ' + topic)
        if kind is CustomMsg:
            report[key]['points'] = message.point_num
            report[key]['max_offset_time_ns'] = max((point.offset_time for point in message.points), default=0)
            if not message.points or message.point_num != len(message.points):
                failures.append('Invalid CustomMsg point count: ' + topic)
        if kind is CameraInfo:
            report[key].update(width=message.width, height=message.height, fx=message.K[0], fy=message.K[4])
            if not all(math.isfinite(value) and value > 0 for value in (message.K[0], message.K[4])):
                failures.append('Invalid intrinsics: ' + topic)
    print(json.dumps({'interfaces': report, 'failures': failures,
                      'note': 'Rates use simulation time; not a flight or FAST-LIO accuracy test.'}, indent=2))
    rospy.signal_shutdown('read-only checks complete')
    raise SystemExit(1 if failures else 0)


if __name__ == '__main__':
    main()
