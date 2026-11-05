#!/usr/bin/env python3
import argparse
import json
import math
import time
from pathlib import Path as FilePath

import rosgraph
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--observe-seconds', type=float, default=45)
    parser.add_argument('--expect-support-blocked', action='store_true')
    options = parser.parse_args()
    rospy.init_node('tabv_live_preview_check', anonymous=True)
    outputs = dict(status={}, odom=None, state=None, path=None, strict_path=None, marker=None)
    heights, faults = [], []

    def status(message):
        outputs['status'] = json.loads(message.data)
        if outputs['status'].get('input_fault'):
            faults.append(outputs['status']['input_fault'])

    def odometry(message):
        outputs['odom'] = message
        heights.append(message.pose.pose.position.z)

    rospy.Subscriber('/tabv/status', String, status, queue_size=10)
    rospy.Subscriber('/tabv/odom', Odometry, odometry, queue_size=10)
    rospy.Subscriber('/iris_0/mavros/state', State, lambda message: outputs.update(state=message), queue_size=1)
    rospy.Subscriber('/tabv/debug_trajectory', Path, lambda message: outputs.update(path=message), queue_size=1)
    rospy.Subscriber('/tabv/trajectory', Path, lambda message: outputs.update(strict_path=message), queue_size=1)
    rospy.Subscriber('/tabv/diagnostics', Marker, lambda message: outputs.update(marker=message), queue_size=1)
    goal_pub = rospy.Publisher('/tabv/rviz_goal', PoseStamped, queue_size=1)
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer)
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline:
        state = outputs['state']
        if outputs['status'].get('input_ready') and outputs['odom'] and state and state.connected:
            break
        time.sleep(.2)
    assert outputs['status'].get('input_ready'), outputs['status']
    assert outputs['state'].connected and not outputs['state'].armed
    assert outputs['status']['ground_height_anchor_active'], outputs['status']
    assert outputs['status']['require_ground_support'] == options.expect_support_blocked, outputs['status']
    faults.clear()
    heights.clear()
    goal_results = []
    for offset in ((.8, 0), (0, .8)):
        previous_id = outputs['status'].get('last_traj_id')
        pose = outputs['odom'].pose.pose.position
        goal = PoseStamped(header=Header(stamp=rospy.Time.now(), frame_id='tabv_map'))
        goal.pose.position.x, goal.pose.position.y = pose.x + offset[0], pose.y + offset[1]
        goal.pose.orientation.w = 1
        sent = goal.header.stamp
        goal_pub.publish(goal)
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            assert outputs['state'].connected and not outputs['state'].armed
            state = outputs['status']
            if options.expect_support_blocked:
                if state.get('planner_state') in ('WAIT_GROUND_SUPPORT', 'TARGET_GROUND_UNSUPPORTED'):
                    break
            elif (state.get('last_traj_id') is not None and state.get('last_traj_id') != previous_id
                  and state.get('trajectory_fresh') and outputs['path'] and outputs['path'].poses
                  and outputs['path'].header.stamp >= sent):
                break
            time.sleep(.1)
        if options.expect_support_blocked:
            assert outputs['status']['planner_state'] in ('WAIT_GROUND_SUPPORT', 'TARGET_GROUND_UNSUPPORTED'), outputs['status']
            assert not outputs['strict_path'] or not outputs['strict_path'].poses
            goal_results.append(dict(goal=[goal.pose.position.x, goal.pose.position.y], result='support_refused'))
            break
        path = outputs['path']
        assert path and path.poses and path.header.stamp >= sent, outputs['status']
        assert outputs['status']['trajectory_fresh'], outputs['status']
        assert path.header.frame_id == 'tabv_map'
        assert not outputs['strict_path'] or not outputs['strict_path'].poses
        assert all(math.isfinite(value) for pose in path.poses for value in
                   (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z))
        endpoint = path.poses[-1].pose.position
        error = math.dist([endpoint.x, endpoint.y, endpoint.z], [goal.pose.position.x, goal.pose.position.y, 0])
        assert error < .25, error
        buffer.lookup_transform('camera_init', 'tabv_map', path.header.stamp, rospy.Duration(3))
        goal_results.append(dict(goal=[goal.pose.position.x, goal.pose.position.y], samples=len(path.poses), endpoint_error=error))
        print('LIVE_GOAL_PASS', json.dumps(goal_results[-1]), flush=True)
    deadline = time.monotonic() + options.observe_seconds
    while time.monotonic() < deadline:
        assert outputs['state'].connected and not outputs['state'].armed
        assert outputs['status'].get('input_ready'), outputs['status']
        assert not outputs['status'].get('input_fault'), outputs['status']
        time.sleep(.2)
    assert not faults, faults
    assert heights and max(abs(value) for value in heights) < .01, (min(heights), max(heights))
    publishers, subscribers, services = rosgraph.Master(rospy.get_name()).getSystemState()
    forbidden = ('cmd_vel', 'setpoint', 'actuator')
    assert not [(topic, nodes) for topic, nodes in publishers
                if any(node in ('/tabv_planner', '/tabv_preview') for node in nodes)
                and any(word in topic for word in forbidden)]
    path_topic = '/tabv/trajectory' if options.expect_support_blocked else '/tabv/debug_trajectory'
    rviz_subscribers = [node for topic, nodes in subscribers if topic == path_topic for node in nodes if 'rviz' in node]
    assert rviz_subscribers, ('RViz is not subscribed', path_topic)
    assert outputs['marker'] and 'NO ACTUATION' in outputs['marker'].text
    report = dict(result='passed', source='live Gazebo + FAST-LIO, no synthetic input', goals=goal_results,
                  observe_seconds=options.observe_seconds, height_min=min(heights), height_max=max(heights),
                  status=outputs['status'], rviz_subscribers=rviz_subscribers, armed=False, no_actuator_publishers=True)
    filename = 'tabv_live_height_strict.json' if options.expect_support_blocked else 'tabv_live_height_debug.json'
    FilePath('/home/uav1/amphibious_ws/docs/validation', filename).write_text(json.dumps(report, indent=2) + '\n')
    print('LIVE_PREVIEW_PASS', json.dumps(report), flush=True)


if __name__ == '__main__':
    main()
