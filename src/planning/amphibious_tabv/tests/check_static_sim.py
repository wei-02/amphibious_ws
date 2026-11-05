#!/usr/bin/env python3
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path


def main():
    for executable in ('gzserver', 'px4'):
        if subprocess.run(['pgrep', '-x', executable], stdout=subprocess.PIPE).stdout.strip():
            raise RuntimeError('Existing simulation detected; refusing duplicate full test')
    os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11331'
    os.environ['ROS_HOSTNAME'] = '127.0.0.1'
    os.environ['GAZEBO_MASTER_URI'] = 'http://127.0.0.1:11355'
    root = Path('/home/uav1/amphibious_ws')
    processes, handles = [], []
    try:
        for command, suffix in ((['roscore', '-p', '11331'], 'master'),
                                (['roslaunch', 'amphibious_bringup', 'tabv_planning_sim.launch', 'rviz:=false', 'gui:=false'], 'simulation')):
            handle = open(root / ('logs/static_support_' + suffix + '.log'), 'w')
            handles.append(handle)
            processes.append(subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True))
            time.sleep(3)
        import rospy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu
        from std_msgs.msg import Bool, String
        from mavros_msgs.msg import State
        rospy.init_node('static_support_check', anonymous=True, disable_signals=True)
        output = {'truth': None, 'lio': None, 'parking': False, 'state': None, 'status': {}}
        samples = []
        rospy.Subscriber('/ground/odom', Odometry, lambda message: output.update(truth=message), queue_size=1)
        rospy.Subscriber('/Odometry', Odometry, lambda message: output.update(lio=message), queue_size=1)
        rospy.Subscriber('/ground/parking_brake_active', Bool, lambda message: output.update(parking=message.data), queue_size=1)
        rospy.Subscriber('/iris_0/mavros/state', State, lambda message: output.update(state=message), queue_size=1)
        rospy.Subscriber('/tabv/status', String, lambda message: output.update(status=json.loads(message.data)), queue_size=1)
        rospy.Subscriber('/iris_0/livox/imu', Imu, lambda message: samples.append([
            message.header.stamp.to_sec(), message.linear_acceleration.x,
            message.linear_acceleration.y, message.linear_acceleration.z]), queue_size=300)
        goal_pub = rospy.Publisher('/tabv/rviz_goal', PoseStamped, queue_size=1)
        deadline = time.monotonic() + 70
        while time.monotonic() < deadline and not output['parking']:
            time.sleep(.2)
        assert output['parking'] and output['truth'], output
        time.sleep(3)
        position = output['truth'].pose.pose.position
        first = [position.x, position.y, position.z]
        maximum, parking_samples, lio_heights = 0, [], []
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            position = output['truth'].pose.pose.position
            maximum = max(maximum, math.hypot(position.x - first[0], position.y - first[1]))
            parking_samples.append(output['parking'])
            if output['lio']:
                lio_heights.append(output['lio'].pose.pose.position.z)
            assert not output['state'].armed, 'Test must remain unarmed'
            time.sleep(.1)
        assert maximum < .03, 'Stationary planar drift %.4fm' % maximum
        assert sum(parking_samples) / len(parking_samples) > .95, 'Parking heartbeat lost'
        goal = PoseStamped()
        goal.header.frame_id, goal.header.stamp = 'tabv_map', rospy.Time.now()
        goal.pose.position.x, goal.pose.orientation.w = .8, 1
        goal_pub.publish(goal)
        time.sleep(3)
        result = dict(stationary_window_wall_seconds=45, maximum_planar_displacement_m=maximum,
                      parking_fraction=sum(parking_samples) / len(parking_samples),
                      lio_z_min=min(lio_heights) if lio_heights else None,
                      lio_z_max=max(lio_heights) if lio_heights else None,
                      status=output['status'], armed=output['state'].armed,
                      imu_acceleration_mean=[sum(sample[index] for sample in samples) / len(samples)
                                             for index in (1, 2, 3)] if samples else None)
        (root / 'docs/validation/static_support_sim.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result), flush=True)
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
