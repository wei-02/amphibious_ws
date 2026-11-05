#!/usr/bin/env python3
import argparse
import json
import os
import signal
import subprocess
import threading
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', choices=['ground', 'air', 'barrier', 'blocked', 'trench', 'unknown', 'bad_odom', 'parked_bias'], default='ground')
    parser.add_argument('--obstacle-only', action='store_true')
    parser.add_argument('--port', type=int, default=11329)
    options = parser.parse_args()
    os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:%d' % options.port
    os.environ['ROS_HOSTNAME'] = '127.0.0.1'
    processes = []
    handles = []
    stop = threading.Event()
    try:
        for command, suffix in ((['roscore', '-p', str(options.port)], 'master'),
                                (['roslaunch', 'amphibious_bringup', 'tabv_planner.launch', 'rviz:=false', 'ground_height_reference:=' + ('true' if options.scenario == 'parked_bias' else 'false'), 'require_ground_support:=' + ('false' if options.obstacle_only else 'true')], 'planner')):
            handle = open('/home/uav1/amphibious_ws/logs/tabv_%s_%s.log' % (options.scenario, suffix), 'w')
            handles.append(handle)
            processes.append(subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True))
            if suffix == 'master':
                import xmlrpc.client
                master = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
                deadline = time.monotonic() + 45
                while time.monotonic() < deadline:
                    try:
                        code, _, run_id = master.getParam('/tabv_test_startup', '/run_id')
                        if code == 1 and run_id:
                            break
                    except OSError:
                        pass
                    assert processes[-1].poll() is None, 'Isolated master exited'
                    time.sleep(.2)
                else:
                    raise AssertionError('Isolated master startup timed out')
            else:
                time.sleep(3)
        import rospy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry, Path
        from sensor_msgs.msg import PointCloud2
        from sensor_msgs import point_cloud2
        from std_msgs.msg import Bool, Header, String
        from mavros_msgs.msg import State
        from visualization_msgs.msg import Marker
        from tabv_plan_manage.msg import Bspline
        from amphibious_tabv.preview_core import sample_bspline
        rospy.init_node('tabv_isolated_check', anonymous=True, disable_signals=True)
        outputs = {'splines': [], 'status': {}, 'paths': [], 'strict_paths': [], 'diagnostic': ''}
        rospy.Subscriber('/tabv/bspline', Bspline, lambda message: outputs['splines'].append(message), queue_size=10)
        rospy.Subscriber('/tabv/status', String, lambda message: outputs.update(status=json.loads(message.data)), queue_size=10)
        rospy.Subscriber('/tabv/debug_trajectory' if options.obstacle_only else '/tabv/trajectory', Path, lambda message: outputs['paths'].append(len(message.poses)), queue_size=10)
        rospy.Subscriber('/tabv/trajectory', Path, lambda message: outputs['strict_paths'].append(len(message.poses)), queue_size=10)
        rospy.Subscriber('/tabv/diagnostics', Marker, lambda message: outputs.update(diagnostic=message.text), queue_size=10)
        odom_pub = rospy.Publisher('/Odometry', Odometry, queue_size=1)
        cloud_pub = rospy.Publisher('/cloud_registered', PointCloud2, queue_size=1)
        goal_pub = rospy.Publisher('/tabv/goal_command', PoseStamped, queue_size=1)
        invalid_pub = rospy.Publisher('/tabv/waypoints', Path, queue_size=1)
        state_pub = rospy.Publisher('/iris_0/mavros/state', State, queue_size=1)
        contact_pub = rospy.Publisher('/ground/wheel_contact', Bool, queue_size=1)
        parking_pub = rospy.Publisher('/ground/parking_brake_active', Bool, queue_size=1)
        feed_values = {'z': -.07 if options.scenario == 'parked_bias' else 0.0}
        points = [[-1 + step * .1, 3, .3] for step in range(30)]
        if options.scenario != 'unknown':
            points += [[column * .1 + .025, row * .1 + .025,
                        -1.0652 if options.scenario == 'trench' and .6 < column * .1 + .025 < 1.6 else -.2652]
                       for column in range(-20, 41) for row in range(-25, 26)]
        if options.scenario == 'barrier':
            points += [[1, -7 + lateral * .15, -.1 + height * .1] for lateral in range(95) for height in range(8)]
        if options.scenario == 'blocked':
            points += [[-.3 + lateral * .1, -.3 + row * .1, -.1 + height * .1]
                       for lateral in range(7) for row in range(7) for height in range(8)]
        if options.scenario == 'parked_bias':
            points = [[point[0], point[1], point[2] - .07] for point in points]
        def feed():
            while not stop.is_set() and not rospy.is_shutdown():
                header = Header(stamp=rospy.Time.now(), frame_id='camera_init')
                odom = Odometry(header=header)
                odom.pose.pose.orientation.w = 1
                odom.pose.pose.position.z = feed_values['z']
                if options.scenario in ('bad_odom', 'parked_bias'):
                    state_pub.publish(State(connected=True, armed=False))
                    contact_pub.publish(Bool(data=True))
                    parking_pub.publish(Bool(data=True))
                odom_pub.publish(odom)
                cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))
                stop.wait(.1)
        worker = threading.Thread(target=feed, daemon=True)
        worker.start()
        deadline = time.monotonic() + 30
        while not outputs['status'].get('input_ready') and time.monotonic() < deadline:
            time.sleep(.1)
        assert outputs['status'].get('input_ready'), outputs
        invalid_pub.publish(Path())
        time.sleep(.5)
        goal = PoseStamped(header=Header(stamp=rospy.Time.now(), frame_id='tabv_map'))
        goal.pose.orientation.w = 1
        goal.pose.position.x = 2.5 if options.scenario == 'trench' else (2 if options.scenario == 'barrier' else 1)
        goal.pose.position.z = 1 if options.scenario == 'air' else 0
        goal_pub.publish(goal)
        deadline = time.monotonic() + 75
        while time.monotonic() < deadline:
            if outputs['splines'] or outputs['status'].get('planner_state') in ('NO_PATH', 'WAIT_GROUND_SUPPORT', 'TARGET_GROUND_UNSUPPORTED'):
                break
            if any(process.poll() is not None for process in processes):
                raise AssertionError('Planner or master exited; inspect logs')
            time.sleep(.1)
        time.sleep(.4)
        if options.scenario == 'blocked' or (options.scenario == 'unknown' and not options.obstacle_only):
            assert outputs['status'].get('planner_state') in ('NO_PATH', 'WAIT_GROUND_SUPPORT'), outputs['status']
        else:
            assert outputs['splines'], outputs['status']
            spline = outputs['splines'][-1]
            assert len(spline.search_points) == len(spline.search_modes) > 0
            assert 0 in spline.search_modes
            if options.scenario in ('air', 'barrier', 'trench'):
                assert 1 in spline.search_modes, list(spline.search_modes)
            else:
                assert 1 not in spline.search_modes, list(spline.search_modes)
            assert any(outputs['paths']), outputs['paths']
            samples = sample_bspline([[point.x, point.y, point.z] for point in spline.pos_pts], spline.knots, spline.order)
            endpoint_error = sum((actual - expected) ** 2 for actual, expected in
                                 zip(samples[-1], [goal.pose.position.x, goal.pose.position.y, goal.pose.position.z])) ** .5
            assert endpoint_error < .25, ('Trajectory did not connect goal', endpoint_error)
            if options.scenario == 'trench':
                assert spline.search_modes[-1] == 0, 'Ground target requires ground end state'
                assert not any(.3 < point[0] < 1.9 and point[2] <= .12 for point in samples), 'Optimized ground trajectory crosses unsupported strip'
            if options.scenario == 'trench':
                assert not any(mode == 0 and .3 < point.x < 1.9
                               for point, mode in zip(spline.search_points, spline.search_modes)), 'Ground sample crosses unsupported trench'
        import rosgraph
        publishers, subscribers, services = rosgraph.Master(rospy.get_name()).getSystemState()
        actuator_names = ('cmd_vel', 'setpoint', 'actuator', '/planning/')
        unexpected = [(topic, nodes) for topic, nodes in publishers
                      if any(node in ('/tabv_planner', '/tabv_preview') for node in nodes)
                      and any(name in topic for name in actuator_names)]
        assert not unexpected, unexpected
        assert outputs['status']['require_ground_support'] == (not options.obstacle_only)
        if options.obstacle_only:
            assert outputs['status']['preview_mode'] == 'obstacle_only_debug'
            assert not any(outputs['strict_paths']), outputs['strict_paths']
            assert 'GROUND / TRENCH SAFETY NOT CHECKED' in outputs['diagnostic'], outputs['diagnostic']
        assert 'NO ACTUATION' in outputs['diagnostic'], outputs['diagnostic']
        validated_status = dict(outputs['status'])
        print('SCENARIO', options.scenario, 'PASS', json.dumps(outputs['status']), flush=True)
        if options.scenario == 'bad_odom':
            feed_values['z'] = .5
            time.sleep(1)
            assert not outputs['status'].get('input_ready'), outputs['status']
            assert outputs['status'].get('input_fault') == 'ODOM_INCONSISTENT_WITH_GROUND_CONTACT', outputs['status']
            assert outputs['paths'][-1] == 0
            print('INVALID_ODOMETRY_BLOCKED PASS', flush=True)
        if options.scenario == 'parked_bias':
            assert validated_status['ground_height_anchor_active'], validated_status
            assert abs(validated_status['ground_height_correction'] - .07) < .001, validated_status
            feed_values['z'] = -.16
            time.sleep(1)
            assert not outputs['status'].get('input_ready'), outputs['status']
            assert outputs['status']['input_fault'] == 'GROUND_HEIGHT_BIAS_EXCESSIVE', outputs['status']
            assert outputs['paths'][-1] == 0
            print('PARKED_BIAS_CORRECTION_AND_LIMIT PASS', flush=True)
        stop.set()
        worker.join(2)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and outputs['status'].get('planner_state') != 'WAIT_INPUT':
            time.sleep(.1)
        assert outputs['status'].get('planner_state') == 'WAIT_INPUT', outputs['status']
        assert outputs['paths'][-1] == 0, outputs['paths'][-5:]
        print('STALE_INPUT_CLEAR PASS; NO_ACTUATOR_PUBLISHERS PASS', flush=True)
        from pathlib import Path
        report = dict(scenario=options.scenario, result='passed', status=validated_status,
                      stale_input_clear=True, no_actuator_publishers=True,
                      invalid_odometry_blocked=options.scenario == 'bad_odom')
        Path('/home/uav1/amphibious_ws/docs/validation/tabv_support_%s.json' % (options.scenario + ('_obstacle_only' if options.obstacle_only else ''))).write_text(
            json.dumps(report, indent=2) + '\n')
    finally:
        stop.set()
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=10)
        for handle in handles:
            handle.close()


if __name__ == '__main__':
    main()
