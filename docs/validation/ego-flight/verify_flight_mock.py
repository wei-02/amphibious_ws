#!/usr/bin/env python3
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
import uuid
import xmlrpc.client

import numpy as np


with socket.socket() as reservation:
    reservation.bind(('127.0.0.1', 0))
    master_port = reservation.getsockname()[1]
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:%d' % master_port
os.environ['ROS_HOSTNAME'] = 'localhost'
output = Path('/home/uav1/amphibious_ws/docs/validation/ego-flight')
processes, handles = [], []
stop = threading.Event()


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
        time.sleep(0.05)
    raise AssertionError('Timeout: ' + description)


def terminate(process):
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=10)


try:
    master = start(['roscore', '-p', str(master_port)], 'mock-master.log')

    def own_master_running():
        if master.poll() is not None:
            raise RuntimeError('Test master failed to start; refusing any ROS action')
        try:
            code, _, master_pid = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/verify_master_owner')
        except (OSError, xmlrpc.client.Error):
            return False
        ancestor = master_pid
        while ancestor > 1 and ancestor != master.pid:
            status = Path('/proc/%d/status' % ancestor).read_text()
            ancestor = int(next(line.split()[1] for line in status.splitlines() if line.startswith('PPid:')))
        if code != 1 or ancestor != master.pid:
            raise RuntimeError('Master is not owned by this test; refusing any ROS action')
        return True

    wait_for(own_master_running, 15, 'owned ephemeral-port ROS master')
    import rospy
    from geometry_msgs.msg import PoseStamped
    from mavros_msgs.msg import ExtendedState, ParamValue, PositionTarget, State
    from mavros_msgs.srv import CommandBool, CommandBoolResponse, ParamGet, ParamGetResponse, ParamSet, ParamSetResponse, SetMode, SetModeResponse
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs import point_cloud2
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool, Header, String
    from std_srvs.srv import Trigger, TriggerResponse
    from traj_utils.msg import Bspline

    rospy.init_node('isolated_mock_flight_test', anonymous=True, disable_signals=True)
    rospy.set_param('/use_sim_time', True)
    namespace = '/mock_uav_' + uuid.uuid4().hex + '/mavros'
    state = State(connected=True, armed=False, mode='POSCTL')
    extended = ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND)
    local_position = np.array([5.0, -2.0, 0.0])
    initial_position = local_position.copy()
    desired = local_position.copy()
    yaw_rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    freeze_lio = False
    rc_exception = 0
    publications, statuses, readies, plans, accepted_goals, calls = [], [], [], [], [], []

    def set_mode(request):
        calls.append(('mode', request.custom_mode))
        state.mode = request.custom_mode
        return SetModeResponse(mode_sent=True)

    def arm(request):
        calls.append(('arm', request.value))
        state.armed = request.value
        return CommandBoolResponse(success=True, result=0)

    def set_parameter(request):
        global rc_exception
        assert request.param_id == 'COM_RCL_EXCEPT'
        rc_exception = request.value.integer
        return ParamSetResponse(success=True, value=ParamValue(integer=rc_exception))

    def setpoint(message):
        global desired
        publications.append(message)
        desired = np.array([message.position.x, message.position.y, message.position.z])

    services = [
        rospy.Service(namespace + '/set_mode', SetMode, set_mode),
        rospy.Service(namespace + '/cmd/arming', CommandBool, arm),
        rospy.Service(namespace + '/param/get', ParamGet, lambda request: ParamGetResponse(success=True, value=ParamValue(integer=rc_exception))),
        rospy.Service(namespace + '/param/set', ParamSet, set_parameter),
        rospy.Service('/gazebo/get_world_properties', Trigger, lambda request: TriggerResponse(True, 'MOCK ONLY')),
    ]
    subscribers = [
        rospy.Subscriber(namespace + '/setpoint_raw/local', PositionTarget, setpoint, queue_size=100),
        rospy.Subscriber('/flight/status', String, lambda message: statuses.append(message.data), queue_size=100),
        rospy.Subscriber('/flight/ready', Bool, lambda message: readies.append(message.data), queue_size=100),
        rospy.Subscriber('/planning/bspline', Bspline, plans.append, queue_size=100),
        rospy.Subscriber('/planning/goal', PoseStamped, accepted_goals.append, queue_size=100),
    ]
    clock_publisher = rospy.Publisher('/clock', Clock, queue_size=1)
    state_publisher = rospy.Publisher(namespace + '/state', State, queue_size=1)
    extended_publisher = rospy.Publisher(namespace + '/extended_state', ExtendedState, queue_size=1)
    local_publisher = rospy.Publisher(namespace + '/local_position/pose', PoseStamped, queue_size=1)
    lio_publisher = rospy.Publisher('/Odometry', Odometry, queue_size=1)
    cloud_publisher = rospy.Publisher('/cloud_registered', PointCloud2, queue_size=1)
    goal_publisher = rospy.Publisher('/planning/goal_command', PoseStamped, queue_size=1)
    points = [(longitudinal / 5, lateral, height / 5)
              for longitudinal in range(-15, 21) for lateral in (-2., 2.) for height in range(0, 16)]
    points += [(1.2, lateral / 10, height / 5) for lateral in range(-3, 4) for height in range(1, 11)]

    def sensors():
        global local_position
        started = time.monotonic()
        previous = started
        while not stop.is_set():
            wall = time.monotonic()
            delta = min(wall - previous, 0.1)
            previous = wall
            stamp = rospy.Time.from_sec(100 + wall - started)
            clock_publisher.publish(Clock(clock=stamp))
            if state.armed:
                target = desired.copy()
                if state.mode == 'AUTO.LAND':
                    target = local_position.copy()
                    target[2] = 0
                displacement = target - local_position
                local_position += displacement * min(1, 0.8 * delta / max(np.linalg.norm(displacement), 1e-9))
                extended.landed_state = ExtendedState.LANDED_STATE_IN_AIR
                if state.mode == 'AUTO.LAND' and local_position[2] < 0.03:
                    local_position[2] = 0
                    state.armed = False
                    extended.landed_state = ExtendedState.LANDED_STATE_ON_GROUND
            state.header.stamp = stamp
            extended.header.stamp = stamp
            state_publisher.publish(state)
            extended_publisher.publish(extended)
            local = PoseStamped(header=Header(stamp=stamp, frame_id='map'))
            local.pose.position.x, local.pose.position.y, local.pose.position.z = local_position
            local.pose.orientation.z = math.sin(math.pi / 4)
            local.pose.orientation.w = math.cos(math.pi / 4)
            local_publisher.publish(local)
            lidar = Odometry(header=Header(stamp=stamp, frame_id='camera_init'), child_frame_id='body')
            lidar_position = yaw_rotation.T @ (local_position - initial_position)
            lidar.pose.pose.position.x, lidar.pose.pose.position.y, lidar.pose.pose.position.z = lidar_position
            lidar.pose.pose.orientation.w = 1.0
            if not freeze_lio:
                lio_publisher.publish(lidar)
            cloud_publisher.publish(point_cloud2.create_cloud_xyz32(lidar.header, points))
            time.sleep(0.02)

    sensor_thread = threading.Thread(target=sensors, daemon=True)
    sensor_thread.start()
    flight = start(['roslaunch', 'amphibious_bringup', 'ego_flight_sim.launch', 'rviz:=false', 'mavros:=' + namespace], 'mock-flight.log')
    rospy.wait_for_service('/flight/takeoff', timeout=20)
    takeoff = rospy.ServiceProxy('/flight/takeoff', Trigger)
    prepare = rospy.ServiceProxy('/flight/prepare', Trigger)
    hold = rospy.ServiceProxy('/flight/hold', Trigger)
    resume = rospy.ServiceProxy('/flight/resume', Trigger)
    land = rospy.ServiceProxy('/flight/land', Trigger)
    time.sleep(2)
    assert not publications and not calls and rc_exception == 0, 'Executor issued controls or changed parameters on startup'
    conflict = rospy.Publisher(namespace + '/setpoint_position/local', PoseStamped, queue_size=1)
    time.sleep(0.3)
    assert not takeoff().success, 'Competing control publisher was not rejected'
    conflict.unregister()
    assert not takeoff().success, 'Missing explicit simulation RC preparation was ignored'
    assert prepare().success and rc_exception == 4
    response = takeoff()
    assert response.success, response.message
    wait_for(lambda: readies and readies[-1], 25, 'takeoff ready')
    assert state.armed and state.mode == 'OFFBOARD'
    assert not prepare().success, 'Airborne parameter changes must be rejected'
    np.testing.assert_allclose(local_position, initial_position + [0, 0, 1], atol=0.16)
    assert len([call for call in calls if call == ('arm', True)]) == 1
    message = PoseStamped(header=Header(frame_id='camera_init'))
    message.pose.position.x = 2.0
    message.pose.position.z = 1.0
    message.pose.orientation.w = 1.0
    goal_publisher.publish(message)
    wait_for(lambda: any(value.startswith('TRACKING:') for value in statuses), 15, 'EGO trajectory handover')
    wait_for(lambda: np.linalg.norm(local_position - [5, 0, 1]) < 0.25, 35, '90 degree aligned target arrival')
    assert plans, 'No actual EGO B-spline generated'
    assert all(value.coordinate_frame == PositionTarget.FRAME_LOCAL_NED and value.type_mask == 2496 for value in publications)
    assert hold().success
    time.sleep(0.2)
    count = len(accepted_goals)
    goal_publisher.publish(message)
    time.sleep(0.5)
    assert len(accepted_goals) == count, 'Paused target passed flight gate'
    assert resume().success
    freeze_lio = True
    wait_for(lambda: statuses and statuses[-1].startswith('FAULT:'), 5, 'stale LIO fault')
    assert not readies[-1]
    assert not resume().success, 'Fault must not be resumable without inspection'
    assert land().success
    wait_for(lambda: statuses and statuses[-1].startswith('LANDED:'), 12, 'AUTO.LAND and disarm')
    terminate(flight)
    freeze_lio = False
    statuses.clear()
    readies.clear()
    desired = local_position.copy()
    flight = start(['roslaunch', 'amphibious_bringup', 'ego_flight_sim.launch', 'rviz:=false', 'mavros:=' + namespace], 'mock-mode-loss.log')
    rospy.wait_for_service('/flight/takeoff', timeout=20)
    time.sleep(2)
    response = takeoff()
    assert response.success, response.message
    wait_for(lambda: readies and readies[-1], 25, 'second flight ready')
    state.mode = 'POSCTL'
    wait_for(lambda: statuses and statuses[-1].startswith('RELEASED:'), 3, 'pilot mode override release')
    published_count = len(publications)
    calls_count = len(calls)
    time.sleep(1.2)
    assert len(publications) == published_count, 'Setpoints continued after pilot override'
    assert len(calls) == calls_count, 'Executor reclaimed FCU after pilot override'
    report = {
        'passed': True,
        'scope': 'actual EGO + executor against synthetic ideal-motion FCU and sensors, NOT PX4/Gazebo flight',
        'isolation': 'ephemeral port, verified master process ancestry, UUID mock FCU namespace',
        'checks': ['no startup control or parameter changes', 'publisher conflict rejection', 'explicit simulation preparation', 'explicit OFFBOARD and arm',
                   'vertical takeoff', 'actual EGO B-spline following', '90-degree frame alignment',
                   'target arrival', 'hold/resume gate', 'stale LIO fault', 'explicit landing',
                   'pilot override releases control without reclaim'],
        'bspline_messages': len(plans),
        'setpoint_messages': len(publications),
        'service_calls': calls,
    }
    (output / 'mock-result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)
finally:
    for process in reversed(processes):
        terminate(process)
    stop.set()
    for handle in handles:
        handle.close()
