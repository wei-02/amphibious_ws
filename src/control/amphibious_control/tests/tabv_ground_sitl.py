#!/usr/bin/env python3
import argparse
import json
import math
import time
from pathlib import Path as FilePath

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped, Twist
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--execute-sitl', action='store_true')
    args = parser.parse_args()
    if not args.execute_sitl:
        parser.error('Explicit simulation motion authorization required; never run on hardware')
    rospy.init_node('tabv_ground_sitl_check', anonymous=True)
    startup_deadline = time.monotonic() + 30
    while not rospy.get_param('/tabv_ground/simulation_only', False) and time.monotonic() < startup_deadline:
        time.sleep(.1)
    assert rospy.get_param('/use_sim_time', False)
    assert rospy.get_param('/tabv_ground/simulation_only', False)
    outputs, events, samples = {}, [], []

    def receive(message, name):
        outputs[name] = message

    def physical(message):
        if 'iris_0' in message.name:
            pose = message.pose[message.name.index('iris_0')]
            point = [pose.position.x, pose.position.y, pose.position.z]
            outputs['physical'] = point
            samples.append([rospy.Time.now().to_sec()] + point)

    rospy.Subscriber('/tabv_ground/status', String, receive, callback_args='status', queue_size=1)
    rospy.Subscriber('/tabv/status', String, receive, callback_args='planner', queue_size=1)
    rospy.Subscriber('/iris_0/mavros/state', State, receive, callback_args='fcu', queue_size=1)
    rospy.Subscriber('/ground/cmd_vel', Twist, receive, callback_args='command', queue_size=1)
    rospy.Subscriber('/tabv/odom', Odometry, receive, callback_args='odom', queue_size=1)
    rospy.Subscriber('/tabv/ground_trajectory', Path, receive, callback_args='path', queue_size=1)
    rospy.Subscriber('/gazebo/model_states', ModelStates, physical, queue_size=1)
    publisher = rospy.Publisher('/tabv/goal_command', PoseStamped, queue_size=1)

    def status():
        return json.loads(outputs['status'].data) if 'status' in outputs else {}

    def wait(condition, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if rospy.is_shutdown():
                raise RuntimeError('ROS shutdown')
            if 'fcu' in outputs and outputs['fcu'].armed:
                raise RuntimeError('Unexpected arming during ground-only test')
            if condition():
                events.append(label)
                print('PASS ' + label, flush=True)
                return
            if label == 'ground target reached and stationary' and status().get('state') in ('FAULT', 'CANCELED'):
                raise RuntimeError(str(status()))
            time.sleep(.1)
        raise RuntimeError('Timeout ' + label + ': ' + str(status()))

    def goal(target):
        message = PoseStamped()
        message.header.stamp, message.header.frame_id = rospy.Time.now(), 'tabv_map'
        message.pose.position.x, message.pose.position.y = target
        message.pose.orientation.w = 1
        publisher.publish(message)
        print('GOAL', target, flush=True)

    result, error = 'failed', None
    try:
        wait(lambda: status().get('ready') and outputs.get('physical') and outputs.get('fcu') and publisher.get_num_connections() > 0, 120, 'ground inputs and authority ready')
        time.sleep(1)
        initial = list(outputs['physical'])
        for target in ((.8, 0), (.8, 1.0), (3.0, 1.2)):
            goal(target)
            wait(lambda: status().get('goal') == list(target), 10, 'new ground goal accepted')
            wait(lambda: status().get('state') == 'TRACKING' and outputs.get('path') and len(outputs['path'].poses) > 2,
                 40, 'TABV ground trajectory accepted')
            wait(lambda: status().get('state') == 'SUCCEEDED', 150, 'ground target reached and stationary')
            pose = outputs['odom'].pose.pose.position
            assert math.hypot(pose.x - target[0], pose.y - target[1]) < .18
            assert math.dist([initial[0] + target[0], initial[1] + target[1]], outputs['physical'][:2]) < .25, 'Physical ground target error'
            print('PHYSICAL', outputs['physical'], flush=True)
        assert math.dist(initial[:2], outputs['physical'][:2]) > .7, 'No physical movement'
        assert max(row[3] for row in samples) < .4, 'Ground test unexpectedly airborne'
        goal((5.3, 1.2))
        wait(lambda: status().get('goal') == [5.3, 1.2], 10, 'wall-side target accepted')
        wait(lambda: status().get('state') == 'WAIT_PLAN' and 'NO_PATH' in status().get('reason', ''), 45, 'wall blocks ground-only planning')
        stopped = list(outputs['physical'])
        time.sleep(3)
        assert math.dist(stopped[:2], outputs['physical'][:2]) < .12, 'Ground robot did not stop for wall'
        response = rospy.ServiceProxy('/tabv_ground/cancel', Trigger)()
        assert response.success
        wait(lambda: status().get('state') == 'CANCELED', 5, 'cancel')
        time.sleep(1)
        assert abs(outputs['command'].linear.x) < .001 and abs(outputs['command'].angular.z) < .001
        result = 'passed'
    except Exception as failure:
        error = str(failure)
        print('FAIL', error, flush=True)
    finally:
        try:
            rospy.ServiceProxy('/tabv_ground/cancel', Trigger)()
        except rospy.ServiceException:
            pass
    report = dict(result=result, error=error, events=events, final_status=status(),
                  physical=outputs.get('physical'), armed=outputs['fcu'].armed if 'fcu' in outputs else None,
                  localization=rospy.get_param('/tabv_sim_localization/pose_source', 'px4_sim'),
                  localization_note='ground_sim uses Gazebo chassis TRUE pose, not encoders or FAST-LIO', flat_floor_prior=rospy.get_param('/tabv_preview/known_flat_ground', False))
    directory = FilePath('/home/uav1/amphibious_ws/docs/validation')
    (directory / 'tabv_ground_sitl.json').write_text(json.dumps(report, indent=2) + '\n')
    (directory / 'tabv_ground_physical.json').write_text(json.dumps(samples) + '\n')
    print(json.dumps(report), flush=True)
    if result != 'passed':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
