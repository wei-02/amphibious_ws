#!/usr/bin/env python3
import json
import threading
import time

import rospy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Header, String
from visualization_msgs.msg import Marker, MarkerArray
from tabv_plan_manage.msg import Bspline

from amphibious_control.hybrid_trajectory import AIR, GROUND, analyze_hybrid_plan


class HybridShadow:
    def __init__(self):
        self.lock = threading.RLock()
        self.frame = rospy.get_param('~frame', 'tabv_map')
        self.minimum_samples = int(rospy.get_param('~minimum_mode_samples', 3))
        self.minimum_distance = float(rospy.get_param('~minimum_mode_distance', 0.2))
        self.maximum_ground_height = float(rospy.get_param('~maximum_ground_height', 0.18))
        self.minimum_air_peak = float(rospy.get_param('~minimum_air_peak', 0.45))
        self.require_ground_goal = bool(rospy.get_param('~require_ground_goal', True))
        self.last_plan_wall = 0.0
        self.last_traj_id = None
        self.preview = {}
        self.state = 'WAIT_INPUT'
        self.status = rospy.Publisher('/tabv_hybrid/shadow_status', String, queue_size=1, latch=True)
        self.path = rospy.Publisher('/tabv_hybrid/shadow_path', Path, queue_size=1, latch=True)
        self.markers = rospy.Publisher('/tabv_hybrid/shadow_markers', MarkerArray, queue_size=1, latch=True)
        self.validated = rospy.Publisher('/tabv_hybrid/validated_bspline', Bspline, queue_size=1, latch=True)
        self.subscribers = [
            rospy.Subscriber('/tabv_hybrid/bspline', Bspline, self.trajectory, queue_size=1),
            rospy.Subscriber('/tabv_hybrid/status', String, self.planner_status, queue_size=1)]
        self.timer = rospy.Timer(rospy.Duration(0.25), self.tick)
        self.publish_status('WAIT_INPUT', 'Waiting for a fresh validated mixed TABV plan')

    def publish_status(self, state, reason, plan=None):
        document = dict(state=state, reason=reason, actuation_enabled=False,
                        last_traj_id=self.last_traj_id, preview=self.preview)
        if plan is not None:
            document.update(mode_sequence=[run['mode'] for run in plan['runs']],
                            ground_samples=plan['ground_samples'], air_samples=plan['air_samples'],
                            runs=plan['runs'], transitions=plan['transitions'])
        self.state = state
        self.status.publish(String(data=json.dumps(document)))

    def clear(self, state, reason):
        self.last_plan_wall = 0.0
        self.last_traj_id = None
        self.path.publish(Path(header=Header(stamp=rospy.Time.now(), frame_id=self.frame)))
        self.markers.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        self.publish_status(state, reason)

    def planner_status(self, message):
        with self.lock:
            try:
                self.preview = json.loads(message.data)
            except ValueError:
                self.clear('BLOCKED', 'Invalid TABV preview status')
                return
            if self.preview.get('execution_enabled') or self.preview.get('preview_mode') != 'hybrid_shadow':
                self.clear('BLOCKED', 'Shadow executor requires planning-only hybrid_shadow preview')
                return
            planner_state = self.preview.get('planner_state', 'WAIT_INPUT')
            if not self.preview.get('input_ready') or planner_state in (
                    'WAIT_INPUT', 'NO_PATH', 'WAIT_GROUND_SUPPORT', 'TARGET_GROUND_UNSUPPORTED',
                    'REJECTED_UNSUPPORTED_TRAJECTORY', 'PLANNER_STALE', 'TRAJECTORY_STALE'):
                self.clear(planner_state, 'TABV mixed plan is not currently valid')

    def trajectory(self, message):
        with self.lock:
            try:
                plan = analyze_hybrid_plan(
                    [[point.x, point.y, point.z] for point in message.search_points],
                    list(message.search_modes), self.minimum_samples, self.minimum_distance,
                    self.maximum_ground_height, self.minimum_air_peak, self.require_ground_goal)
            except ValueError as error:
                self.clear('REJECTED_PLAN', str(error))
                return
            header = Header(stamp=rospy.Time.now(), frame_id=self.frame)
            path = Path(header=header)
            for value in plan['points']:
                pose = PoseStamped(header=header)
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = value
                pose.pose.orientation.w = 1.0
                path.poses.append(pose)
            markers = [Marker(action=Marker.DELETEALL)]
            for identifier, run in enumerate(plan['runs']):
                marker = Marker(header=header, ns='shadow_mode_runs', id=identifier,
                                type=Marker.LINE_STRIP, action=Marker.ADD)
                marker.scale.x, marker.pose.orientation.w, marker.color.a = 0.09, 1.0, 1.0
                if run['mode'] == GROUND:
                    marker.color.r, marker.color.g, marker.color.b = 0.1, 0.5, 1.0
                else:
                    marker.color.r, marker.color.g, marker.color.b = 1.0, 0.45, 0.0
                marker.points = [Point(x=value[0], y=value[1], z=value[2])
                                 for value in plan['points'][run['start']:run['end'] + 1]]
                markers.append(marker)
            for identifier, transition in enumerate(plan['transitions'], 1000):
                marker = Marker(header=header, ns='shadow_transitions', id=identifier,
                                type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = transition['point']
                marker.pose.position.z += 0.3
                marker.pose.orientation.w, marker.scale.z, marker.color.a = 1.0, 0.18, 1.0
                marker.color.r = marker.color.g = marker.color.b = 1.0
                marker.text = 'TAKEOFF' if transition['to_mode'] == AIR else 'LAND'
                markers.append(marker)
            self.last_plan_wall = time.monotonic()
            self.last_traj_id = message.traj_id
            self.path.publish(path)
            self.markers.publish(MarkerArray(markers=markers))
            self.validated.publish(message)
            self.publish_status('SHADOW_READY', 'Mixed TABV plan validated; no control commands are published', plan)

    def tick(self, event):
        with self.lock:
            if self.last_plan_wall and time.monotonic() - self.last_plan_wall > 5.0:
                self.clear('TRAJECTORY_STALE', 'Mixed TABV plan heartbeat expired')


if __name__ == '__main__':
    rospy.init_node('tabv_hybrid_shadow')
    HybridShadow()
    rospy.spin()
