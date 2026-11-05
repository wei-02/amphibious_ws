#!/usr/bin/env python3
import json
import os
from pathlib import Path
import signal
import subprocess
import time


os.environ['ROS_MASTER_URI'] = 'http://localhost:11352'
os.environ['ROS_HOSTNAME'] = 'localhost'
output = Path('/home/uav1/amphibious_ws/docs/validation/ego-integration')
processes, handles = [], []


def start(command, filename):
    handle = (output / filename).open('w')
    handles.append(handle)
    process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(process)
    return process


try:
    start(['roscore', '-p', '11352'], 'recorded-master.log')
    time.sleep(4)
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    rospy.init_node('recorded_input_chain_check', anonymous=True, disable_signals=True)
    rospy.set_param('/use_sim_time', True)
    odometry, clouds, maps = [], [], []
    subscribers = [
        rospy.Subscriber('/Odometry', Odometry, odometry.append, queue_size=100),
        rospy.Subscriber('/cloud_registered', PointCloud2, lambda message: clouds.append((message.header.frame_id, message.width * message.height)), queue_size=1),
        rospy.Subscriber('/ego_planner/grid_map/occupancy_inflate', PointCloud2, lambda message: maps.append((message.header.frame_id, message.width * message.height)), queue_size=1),
    ]
    start(['roslaunch', 'amphibious_bringup', 'fastlio_sim.launch', 'rviz:=false'], 'recorded-fastlio.log')
    start(['roslaunch', 'amphibious_bringup', 'ego_sim.launch', 'rviz:=false'], 'recorded-planner.log')
    time.sleep(4)
    playback = start(['rosbag', 'play', '--clock', '-r', '0.5', '/tmp/amphibious-lio-stationary.bag', '--topics', '/iris_0/livox/lidar', '/iris_0/livox/imu'], 'recorded-playback.log')
    playback.wait(timeout=90)
    time.sleep(1)
    assert odometry and clouds and maps, 'Missing a stage in recorded input chain'
    assert max(count for _, count in maps) > 0, 'No nonempty EGO map from FAST-LIO'
    assert all(frame == 'camera_init' for frame, _ in clouds + maps), 'Frame mismatch'
    norms = [(message.pose.pose.position.x ** 2 + message.pose.pose.position.y ** 2 + message.pose.pose.position.z ** 2) ** 0.5 for message in odometry]
    report = {
        'test': 'old recorded lidar/IMU -> rebuilt FAST-LIO -> EGO map; no target or controls',
        'passed_transport_chain': True,
        'odometry_messages': len(odometry),
        'registered_cloud_messages': len(clouds),
        'inflated_map_messages': len(maps),
        'max_inflated_map_points': max(count for _, count in maps),
        'frame': 'camera_init',
        'max_position_norm_m': max(norms),
        'max_published_body_speed_m_s': max((message.twist.twist.linear.x ** 2 + message.twist.twist.linear.y ** 2 + message.twist.twist.linear.z ** 2) ** 0.5 for message in odometry),
        'limitation': 'Old recording predates scan fix; transport success does not validate localization accuracy or collision avoidance.',
    }
    (output / 'recorded-result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)
finally:
    for process in reversed(processes):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=25)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
    for handle in handles:
        handle.close()
