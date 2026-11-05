#!/usr/bin/env python3
import json
import math
import os
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path


def main():
    os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11335'
    os.environ['ROS_HOSTNAME'] = '127.0.0.1'
    os.environ['GAZEBO_MASTER_URI'] = 'http://127.0.0.1:11356'
    root = Path('/home/uav1/amphibious_ws')
    processes, handles = [], []
    stop = threading.Event()
    try:
        for command, suffix in ((['roscore', '-p', '11335'], 'master'),
                                (['roslaunch', 'gazebo_ros', 'empty_world.launch', 'gui:=false',
                                  'world_name:=' + str(root / 'src/description/amphibious_description/worlds/hybrid_arena.world')], 'physics')):
            handle = open(root / ('logs/parking_test_' + suffix + '.log'), 'w')
            handles.append(handle)
            processes.append(subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True))
            time.sleep(3)
        import rospy
        from gazebo_msgs.srv import SpawnModel
        from geometry_msgs.msg import Pose, Twist
        from nav_msgs.msg import Odometry
        from mavros_msgs.msg import State
        from std_msgs.msg import Bool
        rospy.init_node('parking_physics_check', anonymous=True, disable_signals=True)
        outputs = {'parking': False, 'contact': False, 'odom': None}
        state = {'armed': False, 'drive': False, 'feed': True}
        rospy.Subscriber('/ground/parking_brake_active', Bool, lambda message: outputs.update(parking=message.data), queue_size=1)
        rospy.Subscriber('/ground/wheel_contact', Bool, lambda message: outputs.update(contact=message.data), queue_size=1)
        rospy.Subscriber('/ground/odom', Odometry, lambda message: outputs.update(odom=message), queue_size=1)
        state_pub = rospy.Publisher('/iris_0/mavros/state', State, queue_size=1)
        drive_pub = rospy.Publisher('/ground/drive_enabled', Bool, queue_size=1)
        command_pub = rospy.Publisher('/ground/cmd_vel', Twist, queue_size=1)
        def feed():
            while not stop.is_set():
                if state['feed']:
                    state_pub.publish(State(connected=True, armed=state['armed']))
                drive_pub.publish(Bool(data=state['drive']))
                command_pub.publish(Twist())
                stop.wait(.05)
        worker = threading.Thread(target=feed, daemon=True)
        worker.start()
        command = ['python3', str(root / 'src/description/amphibious_description/scripts/render_model.py'),
                   '--mounts', str(root / 'src/description/amphibious_description/config/sensor_mounts.yaml'),
                   '--ground-config', str(root / 'src/description/amphibious_description/config/chassis.yaml')]
        tree = ET.fromstring(subprocess.check_output(command))
        for parent in list(tree.iter()):
            for child in list(parent):
                if child.tag == 'sensor' or (child.tag == 'plugin' and child.get('name') != 'amphibious_ground_drive'):
                    parent.remove(child)
        rospy.wait_for_service('/gazebo/spawn_sdf_model', timeout=50)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z, pose.orientation.w = -3, -2, .2, 1
        response = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)(
            'parking_test', ET.tostring(tree, encoding='unicode'), '', pose, 'world')
        assert response.success, response.status_message
        deadline = time.monotonic() + 20
        while not (outputs['parking'] and outputs['odom']) and time.monotonic() < deadline:
            time.sleep(.1)
        assert outputs['parking'] and outputs['contact'], outputs
        time.sleep(3)
        first = outputs['odom'].pose.pose.position
        first = (first.x, first.y)
        largest = 0
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            position = outputs['odom'].pose.pose.position
            largest = max(largest, math.hypot(position.x - first[0], position.y - first[1]))
            assert outputs['parking'], 'Parking unexpectedly released'
            time.sleep(.1)
        assert largest < .02, 'Stationary model moved %.4fm' % largest
        state['armed'] = True
        time.sleep(.4)
        assert not outputs['parking'], 'Must release when armed'
        state['armed'], state['drive'] = False, True
        time.sleep(.4)
        assert not outputs['parking'], 'Must release when driving'
        state['drive'] = False
        time.sleep(.4)
        assert outputs['parking'], 'Must return to parking'
        state['feed'] = False
        time.sleep(2.3)
        assert not outputs['parking'], 'Stale FCU feedback cannot request parking'
        result = dict(parking_physics='passed', stationary_window_wall_seconds=15,
                      maximum_planar_displacement_m=largest,
                      release_on_armed=True, release_on_drive=True, release_on_stale_fcu=True,
                      scope='Isolated Gazebo model, no PX4; synthetic FCU state for brake policy testing only')
        print(json.dumps(result), flush=True)
        (root / 'docs/validation/parking_physics.json').write_text(json.dumps(result, indent=2) + '\n')
    finally:
        stop.set()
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
