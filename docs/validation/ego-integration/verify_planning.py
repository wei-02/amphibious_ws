#!/usr/bin/env python3
import json
import os
from pathlib import Path
import signal
import subprocess
import time


os.environ['ROS_MASTER_URI'] = 'http://localhost:11351'
os.environ['ROS_HOSTNAME'] = 'localhost'
root = Path('/home/uav1/amphibious_ws')
output = root / 'docs/validation/ego-integration'
output.mkdir(parents=True, exist_ok=True)
processes = []
handles = []


def start(command, name):
    handle = (output / name).open('w')
    handles.append(handle)
    process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(process)
    return process


try:
    start(['roscore', '-p', '11351'], 'smoke-master.log')
    time.sleep(4)
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs import point_cloud2
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Header
    from traj_utils.msg import Bspline
    from visualization_msgs.msg import Marker

    rospy.init_node('planning_isolated_verification', anonymous=True, disable_signals=True)
    start(['roslaunch', 'amphibious_bringup', 'ego_sim.launch', 'rviz:=false'], 'smoke-planner.log')
    odometry = rospy.Publisher('/Odometry', Odometry, queue_size=1)
    cloud = rospy.Publisher('/cloud_registered', PointCloud2, queue_size=1)
    command = rospy.Publisher('/planning/goal_command', PoseStamped, queue_size=1)
    clicked = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
    goals, splines, maps, markers = [], [], [], []
    subscribers = [
        rospy.Subscriber('/planning/goal', PoseStamped, goals.append, queue_size=10),
        rospy.Subscriber('/planning/bspline', Bspline, splines.append, queue_size=10),
        rospy.Subscriber('/ego_planner/grid_map/occupancy_inflate', PointCloud2, maps.append, queue_size=1),
        rospy.Subscriber('/ego_planner/optimal_list', Marker, markers.append, queue_size=10),
    ]
    # 合成几何仅验证接口与规划输出，不用来证明真实雷达定位或避障精度。
    points = [(1.5, lateral / 10.0, height / 10.0)
              for lateral in range(-4, 5) for height in range(0, 26)]

    def sensors(event=None):
        stamp = rospy.Time.now()
        message = Odometry()
        message.header = Header(stamp=stamp, frame_id='camera_init')
        message.child_frame_id = 'body'
        message.pose.pose.position.z = 1.0
        message.pose.pose.orientation.w = 1.0
        odometry.publish(message)
        cloud.publish(point_cloud2.create_cloud_xyz32(message.header, points))

    def goal(publisher, frame, height):
        message = PoseStamped()
        message.header.frame_id = frame
        message.pose.position.x = 3.0
        message.pose.position.z = height
        message.pose.orientation.w = 1.0
        publisher.publish(message)

    time.sleep(4)
    goal(command, 'camera_init', 1.3)
    time.sleep(0.5)
    assert not goals, 'Goal without sensors was accepted'
    timer = rospy.Timer(rospy.Duration(0.1), sensors)
    time.sleep(3)
    goal(command, 'world', 1.3)
    time.sleep(0.5)
    assert not goals, 'Wrong-frame goal was accepted'
    goal(command, 'camera_init', 100.0)
    time.sleep(0.5)
    assert not goals, 'Out-of-bounds goal was accepted'
    timer.shutdown()
    time.sleep(2.5)
    goal(command, 'camera_init', 1.3)
    time.sleep(0.5)
    assert not goals, 'Stale-input goal was accepted'
    timer = rospy.Timer(rospy.Duration(0.1), sensors)
    time.sleep(1)
    goal(command, 'camera_init', 1.3)
    deadline = time.monotonic() + 25
    while time.monotonic() < deadline and not (splines and markers and maps):
        time.sleep(0.2)
    assert goals and abs(goals[-1].pose.position.z - 1.3) < 1e-6, '3D command height was not preserved'
    assert splines and len(splines[-1].pos_pts) >= 4, 'No valid B-spline output'
    assert maps and maps[-1].width * maps[-1].height > 0, 'No inflated obstacle map'
    assert markers and all(marker.header.frame_id == 'camera_init' for marker in markers), 'Wrong visualization frame'
    first_spline = splines[0]
    assert abs(first_spline.pos_pts[-1].z - 1.3) < 0.1, 'Planner ignored command target height'
    goal(clicked, 'camera_init', 0.0)
    time.sleep(1)
    assert abs(goals[-1].pose.position.z - 1.0) < 1e-6, 'RViz fixed height was not applied'
    report = {
        'test': 'isolated synthetic interface smoke test, not live sensor validation',
        'passed': True,
        'accepted_goals': len(goals),
        'bspline_messages': len(splines),
        'inflated_map_points': maps[-1].width * maps[-1].height,
        'marker_frame': markers[-1].header.frame_id,
        'command_height': 1.3,
        'rviz_height': goals[-1].pose.position.z,
        'guards': ['missing sensors', 'wrong frame', 'out of bounds', 'stale sensors'],
        'control_nodes_started': False,
    }
    (output / 'smoke-result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)
finally:
    for process in reversed(processes):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)
    for handle in handles:
        handle.close()
