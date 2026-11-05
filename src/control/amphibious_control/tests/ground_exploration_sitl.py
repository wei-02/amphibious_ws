#!/usr/bin/env python3
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped, Twist
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import String
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--execute-sitl', action='store_true')
    parser.add_argument('--duration', type=float, default=100.0)
    args = parser.parse_args()
    if not args.execute_sitl or not math.isfinite(args.duration) or not 10 <= args.duration <= 180:
        parser.error('Requires --execute-sitl and duration 10..180 seconds; never run on hardware')
    for name in ('px4', 'gzserver'):
        if subprocess.run(['pgrep', '-x', name], stdout=subprocess.DEVNULL).returncode == 0:
            parser.error('Existing ' + name + '; refusing duplicate simulation')
    root = Path('/home/uav1/amphibious_ws')
    directory = root / 'logs' / ('ground_exploration_' + time.strftime('%Y%m%d_%H%M%S'))
    directory.mkdir(parents=True)
    handle = (directory / 'roslaunch.log').open('w')
    launch = subprocess.Popen(
        ['roslaunch', 'amphibious_bringup', 'hybrid_navigation_sim.launch',
         'known_start_radius:=0.9', 'gui:=false', 'rviz:=false',
         'world:=' + str(root / 'src/description/amphibious_description/worlds/ego_swarm.world')],
        stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
    latest, samples = {}, []
    goal_id = None
    result = {'result': 'INCOMPLETE', 'scope': 'actual Gazebo/PX4, ground only; no arming'}

    def receive(message, name):
        if name in ('nav', 'hybrid'):
            value = json.loads(message.data) if name == 'nav' else message.data
        elif name == 'fcu':
            value = {'connected': message.connected, 'armed': message.armed}
        elif name == 'cmd':
            value = [message.linear.x, message.angular.z]
        elif name == 'path':
            value = [[pose.pose.position.x, pose.pose.position.y] for pose in message.poses]
        else:
            pose = message.pose.pose
            quaternion = pose.orientation
            value = {'position': [pose.position.x, pose.position.y, pose.position.z],
                     'yaw': math.atan2(2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                                       1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2))}
        latest[name] = (value, time.monotonic())

    def fresh(name):
        return name in latest and time.monotonic() - latest[name][1] < 2.0

    try:
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            try:
                if rosgraph.Master('/ground_exploration_test').getParam('/use_sim_time'):
                    break
            except Exception:
                pass
            time.sleep(0.2)
        rospy.init_node('ground_exploration_sitl', disable_signals=True)
        subscribers = [rospy.Subscriber(topic, kind, receive, callback_args=name, queue_size=1)
                       for topic, kind, name in (
            ('/ground_nav/status', String, 'nav'), ('/hybrid/status', String, 'hybrid'),
            ('/iris_0/mavros/state', State, 'fcu'), ('/ground/odom', Odometry, 'truth'),
            ('/Odometry', Odometry, 'lio'), ('/ground/cmd_vel', Twist, 'cmd'),
            ('/ground_nav/path', RosPath, 'path'))]
        publisher = rospy.Publisher('/ground_nav/goal', PoseStamped, queue_size=1)
        deadline = time.monotonic() + 65
        while time.monotonic() < deadline:
            if launch.poll() is not None:
                raise RuntimeError('Launch exited during startup')
            if all(fresh(name) for name in ('nav', 'fcu', 'hybrid', 'truth', 'lio')):
                if latest['fcu'][0]['armed']:
                    raise RuntimeError('Unexpected arming')
                if (latest['fcu'][0]['connected'] and latest['hybrid'][0].startswith('GROUND_IDLE')
                        and latest['nav'][0].get('free_cells', 0) > 0 and publisher.get_num_connections()):
                    break
            time.sleep(0.1)
        else:
            raise RuntimeError('Ground readiness timeout')
        time.sleep(2)
        goal = PoseStamped()
        goal.header.frame_id, goal.header.stamp = 'camera_init', rospy.Time.now()
        goal.pose.position.x, goal.pose.position.y = 6.148, 2.134
        goal.pose.orientation.w = 1.0
        goal_id = goal.header.stamp.to_nsec()
        publisher.publish(goal)
        print('GOAL (6.148, 2.134), goal_id=' + str(goal_id), flush=True)
        started, blocked_since = time.monotonic(), None
        previous = None
        while time.monotonic() - started < args.duration:
            time.sleep(0.1)
            if launch.poll() is not None or not all(fresh(name) for name in ('nav', 'fcu', 'truth')):
                raise RuntimeError('Launch exited or feedback lost')
            if latest['fcu'][0]['armed']:
                raise RuntimeError('Unexpected arming')
            sample = {'wall': time.monotonic() - started, 'sim': rospy.Time.now().to_sec(),
                      **{name: entry[0] for name, entry in tuple(latest.items())}}
            samples.append(sample)
            status = sample['nav']
            if status.get('goal_id') != goal_id:
                if sample['wall'] < 2:
                    continue
                raise RuntimeError('Goal not accepted or external goal replaced test')
            key = (status['state'], status.get('navigation_mode'), str(status.get('subgoal')),
                   status.get('reason'))
            if key != previous:
                print(json.dumps({'wall': sample['wall'], 'nav': status, 'truth': sample['truth']}), flush=True)
                previous = key
            if status['state'] in ('SUCCEEDED', 'FAULT', 'CANCELED'):
                break
            if status.get('navigation_mode') == 'BLOCKED':
                blocked_since = blocked_since or time.monotonic()
                if time.monotonic() - blocked_since >= 20:
                    break
            else:
                blocked_since = None
        final = samples[-1]
        state = final['nav']['state']
        outcome = ('GOAL_REACHED' if state == 'SUCCEEDED' else 'FAULT' if state == 'FAULT'
                   else 'SAFE_BLOCKED' if final['nav'].get('navigation_mode') == 'BLOCKED' else 'TIME_LIMIT')
        origin = samples[0]['truth']['position'][:2]
        result.update(result=outcome, goal=[6.148, 2.134], wall_duration=final['wall'],
                      sim_duration=final['sim'] - samples[0]['sim'], final_status=final['nav'],
                      ground_net_displacement=math.dist(origin, final['truth']['position'][:2]),
                      max_distance_from_start=max(math.dist(origin, row['truth']['position'][:2]) for row in samples),
                      absolute_yaw_travel_degrees=math.degrees(sum(abs(math.atan2(
                          math.sin(current['truth']['yaw'] - previous['truth']['yaw']),
                          math.cos(current['truth']['yaw'] - previous['truth']['yaw'])))
                          for previous, current in zip(samples, samples[1:]))))
        print(json.dumps(result), flush=True)
    except Exception as error:
        result.update(result='ERROR', error=str(error))
        raise
    finally:
        if goal_id is not None and latest.get('nav', ({},))[0].get('goal_id') == goal_id:
            try:
                rospy.ServiceProxy('/ground_nav/cancel', Trigger)()
            except rospy.ServiceException:
                pass
        (directory / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
        (directory / 'samples.json').write_text(json.dumps(samples, ensure_ascii=False))
        if launch.poll() is None:
            os.killpg(launch.pid, signal.SIGINT)
            try:
                launch.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGTERM)
                launch.wait(timeout=15)
        handle.close()
        print('RESULT_DIRECTORY=' + str(directory), flush=True)


if __name__ == '__main__':
    main()
