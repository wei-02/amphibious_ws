#!/usr/bin/env python3
import argparse
import json
import math
import time
from pathlib import Path as FilePath

import rosgraph
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import ParamGet
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--execute-sitl', action='store_true')
    options = parser.parse_args()
    if not options.execute_sitl:
        parser.error('Explicit --execute-sitl required; never run on hardware')
    rospy.init_node('tabv_wall_flight_check', anonymous=True)
    assert rospy.get_param('/use_sim_time', False)
    assert rospy.get_param('/tabv_flight/simulation_only', False)
    outputs = dict(ready=False, flight='', planner={}, state=None, odom=None, local=None, path=None, physical=None)
    events, samples, stages = [], [], set()

    def event(text):
        events.append(dict(wall_time=time.time(), sim_time=rospy.Time.now().to_sec(), text=text))
        print(text, flush=True)

    def flight(message):
        outputs['flight'] = message.data
        stage = message.data.split(':')[0]
        if stage not in stages:
            stages.add(stage)
            event('FLIGHT ' + message.data)

    def physical(message):
        if 'iris_0' in message.name:
            pose = message.pose[message.name.index('iris_0')]
            outputs['physical'] = [pose.position.x, pose.position.y, pose.position.z]
            if outputs['state'] and outputs['state'].armed:
                samples.append([rospy.Time.now().to_sec()] + outputs['physical'])

    rospy.Subscriber('/flight/ready', Bool, lambda message: outputs.update(ready=message.data), queue_size=1)
    rospy.Subscriber('/flight/status', String, flight, queue_size=10)
    rospy.Subscriber('/tabv/status', String, lambda message: outputs.update(planner=json.loads(message.data)), queue_size=1)
    rospy.Subscriber('/iris_0/mavros/state', State, lambda message: outputs.update(state=message), queue_size=1)
    rospy.Subscriber('/tabv/odom', Odometry, lambda message: outputs.update(odom=message), queue_size=1)
    rospy.Subscriber('/iris_0/mavros/local_position/pose', PoseStamped, lambda message: outputs.update(local=message), queue_size=1)
    rospy.Subscriber('/tabv/flight_trajectory', Path, lambda message: outputs.update(path=message), queue_size=1)
    rospy.Subscriber('/gazebo/model_states', ModelStates, physical, queue_size=1)
    publisher = rospy.Publisher('/tabv/rviz_goal', PoseStamped, queue_size=1)

    def wait(condition, timeout, label, allow_fault=False):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                event('PASS ' + label)
                return
            if not allow_fault and outputs['flight'].split(':')[0] in ('FAULT', 'RELEASED'):
                raise RuntimeError(outputs['flight'])
            time.sleep(.1)
        raise RuntimeError('Timeout ' + label + '; flight=' + outputs['flight'] + '; planner=' + json.dumps(outputs['planner']))

    def call(name):
        rospy.wait_for_service(name, timeout=10)
        response = rospy.ServiceProxy(name, Trigger)()
        event(name + ': ' + str(response))
        if not response.success:
            raise RuntimeError(name + ': ' + response.message)

    result, error = 'failed', None
    try:
        wait(lambda: outputs['planner'].get('input_ready') and outputs['state'] and outputs['state'].connected
             and outputs['flight'].startswith('IDLE'), 120, 'fresh simulation input')
        assert not outputs['state'].armed
        time.sleep(6)
        services = rosgraph.Master(rospy.get_name()).getSystemState()[2]
        assert any(name == '/gazebo/get_world_properties' for name, nodes in services)
        wait(lambda: rospy.ServiceProxy('/iris_0/mavros/param/get', ParamGet)('COM_RCL_EXCEPT').success, 60, 'PX4 parameters synchronized')
        time.sleep(12)
        call('/flight/prepare')
        call('/flight/takeoff')
        wait(lambda: outputs['flight'].startswith('HOLD') and outputs['ready'], 100, 'takeoff HOLD')
        time.sleep(1.0)
        for target in ((.8, .1), (5.3, 1.2)):
            goal = PoseStamped(header=Header(stamp=rospy.Time.now(), frame_id='tabv_map'))
            goal.pose.position.x, goal.pose.position.y = target
            goal.pose.orientation.w = 1
            publisher.publish(goal)
            event('GOAL ' + str(target))
            sent = goal.header.stamp
            wait(lambda: outputs['path'] and outputs['path'].poses and outputs['path'].header.stamp >= sent
                 and outputs['flight'].startswith('TRACKING'), 55, 'new planned path accepted')
            deadline = time.monotonic() + 220
            errors = []
            while time.monotonic() < deadline:
                if outputs['flight'].split(':')[0] in ('FAULT', 'RELEASED'):
                    raise RuntimeError(outputs['flight'])
                pose = outputs['odom'].pose.pose.position
                error_xy = math.hypot(pose.x - target[0], pose.y - target[1])
                if error_xy < .25 and abs(pose.z - 1.1) < .3:
                    event('PASS target reached error_xy=%.3f physical=%s' % (error_xy, outputs['physical']))
                    break
                if outputs['flight'].startswith('HOLD') and 'planning unavailable' in outputs['flight']:
                    raise RuntimeError(outputs['flight'])
                time.sleep(.1)
            else:
                raise RuntimeError('Target not reached; latest xy error %.3f; holds=%s' % (error_xy, errors[-2:]))
        assert outputs['physical'][0] > 1.65, ('Wall was not crossed', outputs['physical'])
        crossing = [entry for entry in samples if 1.0 < entry[1] < 1.6]
        assert crossing and min(entry[3] for entry in crossing) > .8, 'Insufficient physical wall clearance'
        assert all(-4.0 < entry[2] < 5.0 for entry in crossing), 'Crossing bypassed wall ends'
        call('/flight/hold')
        call('/flight/land')
        wait(lambda: outputs['state'] and not outputs['state'].armed and outputs['flight'].startswith('LANDED'),
             150, 'AUTO.LAND touchdown and disarm', allow_fault=True)
        result = 'passed'
    except Exception as failure:
        error = str(failure)
        event('FAIL ' + error)
        if outputs['state'] and outputs['state'].armed:
            try:
                call('/flight/land')
                wait(lambda: outputs['state'] and not outputs['state'].armed and outputs['flight'].startswith('LANDED'),
                     150, 'failure cleanup landing', allow_fault=True)
            except Exception as cleanup:
                event('CLEANUP FAILED ' + str(cleanup))
    report = dict(result=result, error=error, events=events, stages=sorted(stages),
                  final_flight=outputs['flight'], final_planner=outputs['planner'], physical=outputs['physical'],
                  armed=outputs['state'].armed if outputs['state'] else None, source='Gazebo + PX4 SITL + MAVROS + TABV', localization=rospy.get_param('/tabv_flight/source_frame'))
    FilePath('/home/uav1/amphibious_ws/docs/validation/tabv_wall_flight_sitl.json').write_text(json.dumps(report, indent=2) + '\n')
    FilePath('/home/uav1/amphibious_ws/docs/validation/tabv_wall_flight_physical.json').write_text(json.dumps(samples) + '\n')
    print('RESULT', json.dumps(report), flush=True)
    if result != 'passed':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
