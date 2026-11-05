#!/usr/bin/env python3
import json
import os
import signal
import subprocess
import time


def main():
    active = subprocess.run(['pgrep', '-x', 'gzserver'], stdout=subprocess.PIPE).stdout.strip()
    px4 = subprocess.run(['pgrep', '-x', 'px4'], stdout=subprocess.PIPE).stdout.strip()
    if active or px4:
        raise RuntimeError('Existing Gazebo/PX4 detected; refusing duplicate simulation')
    os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11331'
    os.environ['ROS_HOSTNAME'] = '127.0.0.1'
    os.environ['GAZEBO_MASTER_URI'] = 'http://127.0.0.1:11355'
    processes, handles = [], []
    try:
        for command, suffix in ((['roscore', '-p', '11331'], 'master'),
                                (['roslaunch', 'amphibious_bringup', 'tabv_planning_sim.launch', 'rviz:=false', 'gui:=false'], 'simulation')):
            handle = open('/home/uav1/amphibious_ws/logs/tabv_full_%s.log' % suffix, 'w')
            handles.append(handle)
            processes.append(subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True))
            time.sleep(3)
        import rospy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry, Path
        from std_msgs.msg import Header, String
        from mavros_msgs.msg import State
        rospy.init_node('tabv_full_check', anonymous=True, disable_signals=True)
        outputs = {'status': {}, 'odom': None, 'state': None, 'path_count': 0}
        rospy.Subscriber('/tabv/status', String, lambda message: outputs.update(status=json.loads(message.data)), queue_size=1)
        rospy.Subscriber('/tabv/odom', Odometry, lambda message: outputs.update(odom=message), queue_size=1)
        rospy.Subscriber('/iris_0/mavros/state', State, lambda message: outputs.update(state=message), queue_size=1)
        rospy.Subscriber('/tabv/trajectory', Path, lambda message: outputs.update(path_count=len(message.poses)), queue_size=1)
        goal_pub = rospy.Publisher('/tabv/rviz_goal', PoseStamped, queue_size=1)
        deadline = time.monotonic() + 110
        while time.monotonic() < deadline:
            if outputs['status'].get('input_ready') and outputs['state'] and outputs['state'].connected:
                break
            assert all(process.poll() is None for process in processes), 'Simulation launch exited'
            time.sleep(.2)
        print('FULL_SIM_INPUT', json.dumps(outputs['status']), flush=True)
        assert outputs['status'].get('input_ready'), 'No fresh FAST-LIO input'
        assert outputs['state'] and outputs['state'].connected and not outputs['state'].armed, 'FCU must be connected and unarmed'
        for offset in ((.8, 0), (0, .8), (-.8, 0), (0, -.8)):
            odom = outputs['odom']
            goal = PoseStamped(header=Header(stamp=rospy.Time.now(), frame_id='tabv_map'))
            goal.pose.position.x = odom.pose.pose.position.x + offset[0]
            goal.pose.position.y = odom.pose.pose.position.y + offset[1]
            goal.pose.orientation.w = 1
            goal_pub.publish(goal)
            deadline = time.monotonic() + 12
            while time.monotonic() < deadline:
                assert not outputs['state'].armed, 'Unexpected armed state'
                if outputs['status'].get('planner_state') in ('WAIT_GROUND_SUPPORT', 'TARGET_GROUND_UNSUPPORTED'):
                    break
                if outputs['path_count'] > 0 and outputs['status'].get('trajectory_fresh'):
                    break
                time.sleep(.2)
            if outputs['status'].get('planner_state') == 'WAIT_GROUND_SUPPORT':
                assert outputs['path_count'] == 0, 'Unknown support must not retain trajectory'
                print('FULL_SIM_SUPPORT_GUARD PASS; NO TRAJECTORY - GROUND OBSERVATIONS REQUIRED', json.dumps(outputs['status']), flush=True)
                return
            if outputs['path_count'] > 0 and outputs['status'].get('trajectory_fresh'):
                break
        assert outputs['path_count'] > 0 and outputs['status'].get('trajectory_fresh'), outputs['status']
        print('FULL_SIM_PLANNING PASS', json.dumps(outputs['status']), 'samples=', outputs['path_count'], 'armed=', outputs['state'].armed, flush=True)
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=35)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=15)
        for handle in handles:
            handle.close()


if __name__ == '__main__':
    main()
