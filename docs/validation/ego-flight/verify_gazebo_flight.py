#!/usr/bin/env python3
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import xmlrpc.client

import numpy as np


root = Path('/home/uav1/amphibious_ws')
output = root / 'docs/validation/ego-flight'
processes, handles = [], []
report = {'scope': 'dedicated Gazebo/PX4 instance 7, real simulated lidar/IMU and FAST-LIO', 'passed': False}


def descendant(process_id, owner):
    while process_id > 1 and process_id != owner.pid:
        status = Path('/proc/%d/status' % process_id).read_text()
        process_id = int(next(line.split()[1] for line in status.splitlines() if line.startswith('PPid:')))
    return process_id == owner.pid and owner.poll() is None


def start(command, filename):
    handle = (output / filename).open('w')
    handles.append(handle)
    process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(process)
    return process


def wait_for(predicate, timeout, description):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.1)
    raise RuntimeError('Timeout: ' + description)


def available_port():
    with socket.socket() as reservation:
        reservation.bind(('127.0.0.1', 0))
        return reservation.getsockname()[1]


master_port = available_port()
gazebo_port = available_port()
while gazebo_port == master_port:
    gazebo_port = available_port()
os.environ.update(ROS_MASTER_URI='http://127.0.0.1:%d' % master_port,
                  ROS_HOSTNAME='localhost', GAZEBO_MASTER_URI='http://127.0.0.1:%d' % gazebo_port,
                  DISPLAY=':0', XAUTHORITY='/run/user/1000/gdm/Xauthority')
master = None
state_messages, local_messages, lio_messages, map_messages, statuses, readies, plans = [], [], [], [], [], [], []
try:
    for kind, ports in ((socket.SOCK_STREAM, [4567]),
                        (socket.SOCK_DGRAM, [24547, 34587, 14287, 14037, 13037, 13287, 18577])):
        for port in ports:
            with socket.socket(socket.AF_INET, kind) as reservation:
                reservation.bind(('0.0.0.0', port))
    master = start(['roscore', '-p', str(master_port)], 'gazebo-master.log')

    def owns_master():
        if master.poll() is not None:
            raise RuntimeError('Dedicated ROS master failed to start')
        try:
            code, _, process_id = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/owned_sim_test')
        except (OSError, xmlrpc.client.Error):
            return False
        if code != 1 or not descendant(process_id, master):
            raise RuntimeError('ROS master ownership mismatch; no control allowed')
        return True

    wait_for(owns_master, 15, 'owned ROS master')
    import rospy
    from geometry_msgs.msg import PoseStamped
    from mavros_msgs.msg import State
    from nav_msgs.msg import Odometry
    from sensor_msgs import point_cloud2
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger
    from traj_utils.msg import Bspline
    rospy.init_node('dedicated_gazebo_flight_validation', anonymous=True, disable_signals=True)
    subscribers = [
        rospy.Subscriber('/iris_0/mavros/state', State, state_messages.append, queue_size=1),
        rospy.Subscriber('/iris_0/mavros/local_position/pose', PoseStamped, local_messages.append, queue_size=1),
        rospy.Subscriber('/Odometry', Odometry, lio_messages.append, queue_size=100),
        rospy.Subscriber('/ego_planner/grid_map/occupancy_inflate', PointCloud2, lambda message: map_messages.__setitem__(slice(None), [message]), queue_size=1),
        rospy.Subscriber('/flight/status', String, lambda message: statuses.append(message.data), queue_size=100),
        rospy.Subscriber('/flight/ready', Bool, lambda message: readies.append(message.data), queue_size=1),
        rospy.Subscriber('/planning/bspline', Bspline, plans.append, queue_size=100),
    ]
    simulation_xml = (root / 'src/simulation/amphibious_gazebo/launch/simulation.launch').read_text()
    simulation_xml = simulation_xml.replace('udp://:24540@localhost:34580', 'udp://:24547@localhost:34587')
    simulation_xml = simulation_xml.replace('default="4560"', 'default="4567"').replace('-i 0', '-i 7')
    simulation_xml = simulation_xml.replace('/logs/sitl_iris_0', '/logs/sitl_ego_validation_7')
    simulation_xml = simulation_xml.replace('name="tgt_system" value="1"', 'name="tgt_system" value="8"')
    (root / 'logs/sitl_ego_validation_7').mkdir(exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', suffix='.launch', delete=False) as launch_file:
        launch_file.write(simulation_xml)
        simulation_path = Path(launch_file.name)
    simulation = start(['roslaunch', str(simulation_path), 'gui:=false'], 'gazebo-simulation.log')
    wait_for(lambda: state_messages and state_messages[-1].connected and local_messages, 100, 'dedicated PX4 connection')
    _, _, node_uri = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).lookupNode('/owned_sim_test', '/iris_0/mavros')
    _, _, node_pid = xmlrpc.client.ServerProxy(node_uri).getPid('/owned_sim_test')
    if not descendant(node_pid, simulation):
        raise RuntimeError('MAVROS is not owned by the dedicated simulation; no control allowed')
    _, _, gazebo_uri = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).lookupNode('/owned_sim_test', '/gazebo')
    _, _, gazebo_pid = xmlrpc.client.ServerProxy(gazebo_uri).getPid('/owned_sim_test')
    if not descendant(gazebo_pid, simulation):
        raise RuntimeError('Gazebo is not owned by this test; no control allowed')
    if state_messages[-1].armed:
        raise RuntimeError('Dedicated vehicle unexpectedly armed before test')
    time.sleep(8)
    localization = start(['roslaunch', 'amphibious_bringup', 'fastlio_sim.launch', 'rviz:=false'], 'gazebo-fastlio.log')
    wait_for(lambda: len(lio_messages) >= 20, 70, 'FAST-LIO initialization and data')
    execution = start(['roslaunch', 'amphibious_bringup', 'ego_flight_sim.launch', 'rviz:=false'], 'gazebo-flight.log')
    rospy.wait_for_service('/flight/takeoff', timeout=20)
    time.sleep(3)
    owns_master()
    start_position = local_messages[-1].pose.position
    report['start_local'] = [start_position.x, start_position.y, start_position.z]
    response = rospy.ServiceProxy('/flight/prepare', Trigger)()
    report['prepare_request'] = {'success': response.success, 'message': response.message}
    if not response.success:
        raise RuntimeError('Simulation preparation rejected: ' + response.message)
    response = rospy.ServiceProxy('/flight/takeoff', Trigger)()
    report['takeoff_request'] = {'success': response.success, 'message': response.message}
    if not response.success:
        raise RuntimeError('Takeoff rejected: ' + response.message)

    def ready_or_fault():
        if statuses and statuses[-1].split(':')[0] in ('FAULT', 'RELEASED'):
            raise RuntimeError(statuses[-1])
        return readies and readies[-1]

    wait_for(ready_or_fault, 100, 'real simulated takeoff ready')
    report['takeoff_completed'] = True
    hover_position = local_messages[-1].pose.position
    report['hover_local'] = [hover_position.x, hover_position.y, hover_position.z]
    wait_for(lambda: map_messages and map_messages[-1].width > 0, 20, 'EGO inflated obstacles')
    current = lio_messages[-1].pose.pose.position
    origin = np.array([current.x, current.y, current.z])
    obstacle_points = np.array(list(point_cloud2.read_points(map_messages[-1], field_names=('x', 'y', 'z'), skip_nans=True)))
    target = None
    for direction in ([1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]):
        candidate = origin + np.array(direction)
        samples = origin[None, :] + np.linspace(0, 1, 10)[:, None] * np.array(direction)
        clearance = min(np.linalg.norm(obstacle_points - sample, axis=1).min() for sample in samples)
        if clearance > 0.3:
            target = candidate
            break
    if target is None:
        raise RuntimeError('No clear one-metre candidate in observed local map')
    goal_publisher = rospy.Publisher('/planning/goal_command', PoseStamped, queue_size=1)
    time.sleep(0.5)
    message = PoseStamped()
    message.header.frame_id = 'camera_init'
    message.pose.position.x, message.pose.position.y, message.pose.position.z = target
    message.pose.orientation.w = 1.0
    goal_publisher.publish(message)

    def arrived():
        ready_or_fault()
        position = lio_messages[-1].pose.pose.position
        return plans and np.linalg.norm(np.array([position.x, position.y, position.z]) - target) < 0.25

    wait_for(arrived, 80, 'actual EGO path target arrival')
    def holding_endpoint():
        ready_or_fault()
        return statuses[-1].startswith('HOLD: Trajectory ended')

    wait_for(holding_endpoint, 40, 'trajectory completion and endpoint hold')
    time.sleep(2)
    if not arrived():
        raise RuntimeError('Endpoint hold did not remain within 0.25 m of the LIO goal')
    report['endpoint_hold_verified'] = True
    arrival = lio_messages[-1].pose.pose.position
    report['arrival_error_m'] = float(np.linalg.norm(np.array([arrival.x, arrival.y, arrival.z]) - target))
    report.update(passed=True, target_lio=target.tolist(), trajectory_messages=len(plans))
except Exception as error:
    report['error'] = str(error)
finally:
    if master is not None and state_messages and state_messages[-1].armed:
        try:
            owns_master()
            response = rospy.ServiceProxy('/flight/land', Trigger)()
            report['landing_requested'] = response.success
            wait_for(lambda: state_messages and not state_messages[-1].armed and statuses[-1].startswith('LANDED:'), 70, 'test landing')
            report['landed_and_disarmed'] = True
        except Exception as error:
            report['landing_error'] = str(error)
            report['passed'] = False
    report['last_status'] = statuses[-1:] if statuses else []
    report['lio_messages'] = len(lio_messages)
    for process in reversed(processes):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=25)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
    for handle in handles:
        handle.close()
    if 'simulation_path' in globals():
        simulation_path.unlink(missing_ok=True)
    (output / 'gazebo-result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)
