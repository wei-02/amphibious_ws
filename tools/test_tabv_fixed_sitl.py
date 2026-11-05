import argparse
import json
import math
import time
from pathlib import Path

import rospy
from gazebo_msgs.msg import ModelStates
from mavros_msgs.msg import State, ExtendedState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger

parser = argparse.ArgumentParser()
parser.add_argument('--execute-sitl', action='store_true')
parser.add_argument('--cancel-first', action='store_true')
args = parser.parse_args()
if not args.execute_sitl:
    raise SystemExit('Explicit --execute-sitl required')
rospy.init_node('tabv_fixed_sitl_check', anonymous=True)
if not rospy.get_param('/use_sim_time', False) or rospy.get_param('/tabv_sim_localization/pose_source') != 'gazebo_sim':
    raise SystemExit('Simulation and shared truth required')
latest = {}
events = []
samples = []
started = time.monotonic()

def receive(message, name):
    latest[name] = message

subscribers = [rospy.Subscriber(topic, kind, receive, callback_args=name, queue_size=1)
               for name, topic, kind in (
                   ('mission', '/tabv_mission/status', String),
                   ('hybrid', '/hybrid/status', String),
                   ('flight', '/flight/status', String),
                   ('ground', '/tabv_ground/status', String),
                   ('odom', '/tabv/odom', Odometry),
                   ('local', '/iris_0/mavros/local_position/pose', PoseStamped),
                   ('air_odom', '/tabv_air/odom', Odometry),
                   ('state', '/iris_0/mavros/state', State),
                   ('extended', '/iris_0/mavros/extended_state', ExtendedState),
                   ('models', '/gazebo/model_states', ModelStates))]
subscribers.extend([rospy.Subscriber(topic, kind, receive, callback_args=name, queue_size=1)
                    for name, topic, kind in (
                        ('command', '/ground/cmd_vel_auto', TwistStamped),
                        ('ground_allowed', '/hybrid/ground_allowed', Bool),
                        ('flight_allowed', '/hybrid/takeoff_allowed', Bool))])
time.sleep(3)
if not all(name in latest for name in ('state', 'mission', 'models', 'odom', 'air_odom')) or latest['state'].armed:
    raise SystemExit('Missing feedback or vehicle already armed')
cancel_result = None
if args.cancel_first:
    initial = rospy.ServiceProxy('/tabv_mission/start', Trigger)()
    if not initial.success:
        raise SystemExit('Initial cancellation test start rejected: ' + initial.message)
    time.sleep(5)
    canceled = rospy.ServiceProxy('/tabv_mission/cancel', Trigger)()
    time.sleep(4)
    command = latest['command'].twist
    cancel_result = dict(success=canceled.success, mission=json.loads(latest['mission'].data),
                         command=[command.linear.x, command.angular.z], armed=latest['state'].armed)
    print('CANCEL_TEST', json.dumps(cancel_result), flush=True)
    if not canceled.success or cancel_result['mission']['state'] != 'CANCELED' or latest['state'].armed or abs(command.linear.x) + abs(command.angular.z) > .001:
        raise SystemExit('Cancellation test failed')
response = rospy.ServiceProxy('/tabv_mission/start', Trigger)()
print('START', response, flush=True)
result = {'start': response.success, 'start_reason': response.message, 'cancel_test': cancel_result}
time.sleep(.3)
previous = None
last_sample = 0
while response.success and time.monotonic() - started < 680 and not rospy.is_shutdown():
    mission = json.loads(latest['mission'].data)
    status = (mission['state'], mission['index'], latest.get('hybrid', String()).data,
              latest.get('flight', String()).data)
    if status != previous:
        event = {'elapsed': round(time.monotonic() - started, 2), 'mission': mission,
                 'hybrid': status[2], 'flight': status[3]}
        events.append(event)
        print(json.dumps(event), flush=True)
        previous = status
    if time.monotonic() - last_sample > .5:
        last_sample = time.monotonic()
        position = latest['odom'].pose.pose.position
        air = latest['air_odom'].pose.pose.position
        models = latest['models']
        index = models.name.index('iris_0')
        physical = models.pose[index].position
        samples.append({'elapsed': round(last_sample - started, 2), 'stage': mission['index'],
                        'command': [latest['command'].twist.linear.x, latest['command'].twist.angular.z],
                        'ground_allowed': latest['ground_allowed'].data,
                        'flight_allowed': latest['flight_allowed'].data,
                        'px4_position': [getattr(latest['local'].pose.position, axis) for axis in ('x', 'y', 'z')],
                        'position': [position.x, position.y, position.z],
                        'yaw': math.atan2(2 * (latest['odom'].pose.pose.orientation.w * latest['odom'].pose.pose.orientation.z
                                             + latest['odom'].pose.pose.orientation.x * latest['odom'].pose.pose.orientation.y),
                                          1 - 2 * (latest['odom'].pose.pose.orientation.y ** 2 + latest['odom'].pose.pose.orientation.z ** 2)),
                        'air_position': [air.x, air.y, air.z],
                        'physical': [physical.x, physical.y, physical.z],
                        'armed': latest['state'].armed, 'mode': latest['state'].mode,
                        'landed_state': latest['extended'].landed_state})
    if mission['state'] in ('SUCCEEDED', 'FAULT', 'CANCELED'):
        result['final'] = mission
        break
    time.sleep(.1)
else:
    if response.success:
        result['timeout'] = True
result.update(events=events, samples=samples)
if samples and result.get('final', {}).get('state') == 'SUCCEEDED':
    takeoff_samples = [sample for sample in samples if sample['stage'] == 1]
    air_samples = [sample for sample in samples if sample['stage'] == 2]
    landing_samples = [sample for sample in samples if sample['stage'] == 4]
    takeoff_xy_drift = max(
        (math.dist(takeoff_samples[0]['position'][:2], sample['position'][:2])
         for sample in takeoff_samples), default=float('inf'))
    takeoff_xy_recovery = (math.dist(takeoff_samples[0]['position'][:2], takeoff_samples[-1]['position'][:2])
                           if takeoff_samples else float('inf'))
    result['takeoff_xy_drift_metres'] = takeoff_xy_drift
    result['takeoff_xy_recovery_error_metres'] = takeoff_xy_recovery
    result['checks'] = {
        'all_stages_observed': set(range(5)).issubset({sample['stage'] for sample in samples}),
        'no_authority_overlap': all(not (sample['ground_allowed'] and sample['flight_allowed']) for sample in samples),
        'no_ground_motion_command_while_armed': all(not sample['armed'] or sum(abs(value) for value in sample['command']) < .001 for sample in samples),
        'ground_stages_disarmed': all(not sample['armed'] for sample in samples if sample['stage'] in (0, 4)),
        'final_disarmed_on_ground': not samples[-1]['armed'] and samples[-1]['landed_state'] == 1,
        'final_error_below_015': math.dist(samples[-1]['position'][:2], [6, 1.2]) < .15,
        'air_crossed_wall': any(sample['stage'] == 2 and abs(sample['position'][0] - 4.3) < .25 and sample['position'][2] > .85 for sample in samples),
        'takeoff_xy_recovered_below_015': takeoff_xy_recovery < .15,
        'air_arrival_error_below_012': bool(air_samples) and math.dist(air_samples[-1]['position'], [5.4, 1.2, 1.4]) < .12,
        'landing_handover_error_below_020': bool(landing_samples) and math.dist(landing_samples[0]['position'][:2], [5.4, 1.2]) < .2,
    }
    result['ground_turn_metrics'] = {}
    for stage in (0, 4):
        group = [sample for sample in samples if sample['stage'] == stage]
        turn = sum(abs(math.atan2(math.sin(second['yaw'] - first['yaw']), math.cos(second['yaw'] - first['yaw'])))
                   for first, second in zip(group, group[1:]))
        distance = sum(math.dist(first['position'][:2], second['position'][:2]) for first, second in zip(group, group[1:]))
        in_place_turns = []
        for index, start in enumerate(group):
            window = [sample for sample in group[index:] if sample['elapsed'] <= start['elapsed'] + 5.0]
            window_distance = sum(math.dist(first['position'][:2], second['position'][:2])
                                  for first, second in zip(window, window[1:]))
            window_turn = sum(abs(math.atan2(math.sin(second['yaw'] - first['yaw']), math.cos(second['yaw'] - first['yaw'])))
                              for first, second in zip(window, window[1:]))
            if window_distance < .3:
                in_place_turns.append(window_turn)
        result['ground_turn_metrics'][str(stage)] = dict(
            cumulative_yaw_radians=turn, distance_metres=distance,
            maximum_five_second_in_place_turn_radians=max(in_place_turns, default=0.0))
    result['checks']['no_five_second_in_place_half_turn'] = all(
        metric['maximum_five_second_in_place_turn_radians'] < math.pi
        for metric in result['ground_turn_metrics'].values())
    print('GROUND_TURNS', json.dumps(result['ground_turn_metrics']), flush=True)
    print('CHECKS', json.dumps(result['checks']), flush=True)
output = Path('/home/uav1/amphibious_ws/docs/validation/tabv_fixed_hybrid_sitl.json')
output.write_text(json.dumps(result, indent=2))
print('REPORT', str(output), flush=True)
if response.success and result.get('final', {}).get('state') != 'SUCCEEDED':
    print('CANCEL', rospy.ServiceProxy('/tabv_mission/cancel', Trigger)(), flush=True)
    if latest['state'].armed:
        print('RECOVERY LAND', rospy.ServiceProxy('/hybrid/land', Trigger)(), flush=True)
        deadline = time.monotonic() + 90
        while latest['state'].armed and time.monotonic() < deadline:
            time.sleep(.5)
    print('RECOVERY armed=', latest['state'].armed, flush=True)
if not result.get('start') or result.get('final', {}).get('state') != 'SUCCEEDED' or not all(result.get('checks', {}).values()):
    raise SystemExit(1)
