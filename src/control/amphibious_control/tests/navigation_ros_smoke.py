#!/usr/bin/env python3
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
import sys

os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11340'
os.environ['ROS_HOSTNAME'] = '127.0.0.1'
os.environ.pop('ROS_IP', None)

import rospy
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from mavros_msgs.msg import ExtendedState, State
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger, TriggerResponse


class Smoke:
    def __init__(self):
        self.processes, self.handles, self.latest = [], [], {}
        self.root = Path('/home/uav1/amphibious_ws')
        self.logs = self.root / 'logs/navigation_mock_validation'
        self.logs.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.alive, self.cloud_enabled = True, True
        self.position, self.yaw = [0.0, 0.0, 0.0], 0.0
        self.velocity, self.output = [0.0, 0.0, 0.0], (0.0, 0.0)
        self.flight, self.armed, self.landed = 'IDLE', False, True
        self.air_target, self.transition_at = None, None
        self.calls = []
        self.exploration_test = "--exploration" in sys.argv
        self.obstacle_point = None

    def launch(self, command, name):
        handle = (self.logs / (name + '.log')).open('w')
        self.handles.append(handle)
        process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
        self.processes.append(process)
        return process

    def receive(self, message, name):
        with self.lock:
            self.latest[name] = message
            if name == 'output':
                self.output = (message.linear.x, message.angular.z)

    def service(self, name):
        def callback(request):
            with self.lock:
                self.calls.append(name)
                if name == 'takeoff':
                    self.flight, self.armed, self.landed = 'TAKEOFF', True, False
                    self.transition_at = time.monotonic() + 1
                elif name == 'land':
                    self.flight = 'LANDING'
                    self.transition_at = time.monotonic() + 1
                elif name == 'hold':
                    self.flight, self.air_target = 'HOLD', None
            return TriggerResponse(True, 'MOCK flight service; no FCU connected')
        return callback

    def air_goal(self, message):
        with self.lock:
            self.air_target = [message.pose.position.x, message.pose.position.y, message.pose.position.z]
            self.flight = 'TRACKING'

    def feedback(self):
        points = [(column / 10, row / 10, -0.2652) for column in range(-30, 81) for row in range(-25, 26)]
        started, previous, last_cloud = time.monotonic(), time.monotonic(), -float('inf')
        while self.alive and not rospy.is_shutdown():
            now = time.monotonic()
            delta, previous = min(now - previous, 0.05), now
            stamp = rospy.Time.from_sec(1000 + now - started)
            self.publishers['clock'].publish(Clock(clock=stamp))
            with self.lock:
                if self.transition_at and now >= self.transition_at:
                    if self.flight == 'TAKEOFF':
                        self.position[2], self.flight = 1.0, 'HOLD'
                    elif self.flight == 'LANDING':
                        self.position[2], self.flight = 0.0, 'LANDED'
                        self.armed, self.landed = False, True
                    self.transition_at = None
                self.velocity = [0.0, 0.0, 0.0]
                if self.flight == 'TRACKING' and self.air_target:
                    distance = math.dist(self.position, self.air_target)
                    if distance < 0.02:
                        self.position, self.flight = self.air_target[:], 'HOLD'
                    else:
                        self.velocity = [(goal - value) / distance * 0.4 for value, goal in zip(self.position, self.air_target)]
                        self.position = [value + velocity * delta for value, velocity in zip(self.position, self.velocity)]
                if not self.armed:
                    linear, angular = self.output
                    self.yaw += angular * delta
                    self.velocity = [linear * math.cos(self.yaw), linear * math.sin(self.yaw), 0.0]
                    self.position = [value + velocity * delta for value, velocity in zip(self.position, self.velocity)]
                odom = Odometry()
                odom.header.stamp, odom.header.frame_id = stamp, 'camera_init'
                odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = self.position
                odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
                odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = self.velocity
                self.publishers['odom'].publish(odom)
                ground = Odometry()
                ground.header.stamp, ground.header.frame_id = stamp, 'gazebo_world'
                ground.pose.pose.orientation.w = 1
                ground.twist.twist.linear.x = math.hypot(*self.velocity[:2])
                ground.twist.twist.angular.z = self.output[1] if not self.armed else 0
                self.publishers['ground'].publish(ground)
                state = State()
                state.header.stamp, state.connected, state.armed = stamp, True, self.armed
                state.mode = 'AUTO.LAND' if self.flight == 'LANDING' else 'OFFBOARD' if self.armed else 'MANUAL'
                self.publishers['state'].publish(state)
                extended = ExtendedState()
                extended.header.stamp = stamp
                extended.landed_state = 1 if self.landed else 2
                self.publishers['extended'].publish(extended)
                self.publishers['flight'].publish(String(data=self.flight + ': MOCK'))
                self.publishers['ready'].publish(Bool(data=self.flight in ('HOLD', 'TRACKING')))
            if self.cloud_enabled and now - last_cloud > 0.15:
                visible = points
                if self.exploration_test:
                    visible = [point for point in points if math.hypot(point[0] - self.position[0], point[1] - self.position[1]) < 1.25]
                if self.obstacle_point is not None:
                    visible = visible + [(self.obstacle_point[0], self.obstacle_point[1], -0.0652)]
                self.publishers['cloud'].publish(point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id='camera_init'), visible))
                last_cloud = now
            time.sleep(0.03)

    def wait(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if any(process.poll() is not None for process in self.processes):
                raise RuntimeError('Node exited unexpectedly: ' + label)
            if predicate():
                print('PASS ' + label, flush=True)
                return
            time.sleep(0.05)
        raise RuntimeError('Timeout ' + label + ': ' + str({name: msg.data for name, msg in self.latest.items() if hasattr(msg, 'data')}))

    def status(self, name):
        try:
            return json.loads(self.latest[name].data)
        except (KeyError, ValueError):
            return {}

    def send_ground(self, point):
        message = PoseStamped()
        message.header.stamp, message.header.frame_id = rospy.Time.now(), 'camera_init'
        message.pose.position.x, message.pose.position.y = point
        message.pose.orientation.w = 1
        self.publishers['goal'].publish(message)

    def execute(self):
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 11340))
        self.launch(['roscore', '-p', '11340'], 'master')
        import rosgraph
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            try:
                rosgraph.Master('/navigation_smoke').getPid()
                break
            except Exception:
                time.sleep(0.1)
        rospy.set_param('/use_sim_time', True)
        rospy.init_node('navigation_smoke', disable_signals=True)
        definitions = [('clock','/clock',Clock),('odom','/Odometry',Odometry),('ground','/ground/odom',Odometry),
            ('state','/iris_0/mavros/state',State),('extended','/iris_0/mavros/extended_state',ExtendedState),
            ('flight','/flight/status',String),('ready','/flight/ready',Bool),('cloud','/cloud_registered',PointCloud2),
            ('goal','/move_base_simple/goal',PoseStamped),('manual','/ground/cmd_vel_manual',TwistStamped)]
        self.publishers = {name:rospy.Publisher(topic,kind,queue_size=1) for name,topic,kind in definitions}
        self.subscribers = [rospy.Subscriber(topic,kind,self.receive,callback_args=name,queue_size=1) for topic,kind,name in (
            ('/ground/cmd_vel',Twist,'output'),('/hybrid/status',String,'hybrid'),('/ground_nav/status',String,'nav'),
            ('/mission/status',String,'mission'),('/ground/control_source',String,'source'))]
        self.subscribers.append(rospy.Subscriber('/planning/goal_command',PoseStamped,self.air_goal,queue_size=1))
        self.services = [rospy.Service('/flight/'+name,Trigger,self.service(name)) for name in ('prepare','takeoff','land','hold')]
        self.thread = threading.Thread(target=self.feedback,daemon=True)
        self.thread.start()
        scripts = self.root/'src/control/amphibious_control/scripts'
        self.launch(['python3',str(scripts/'ground_control.py')], 'gateway')
        self.launch(['python3',str(scripts/'mode_manager.py')], 'manager')
        if self.exploration_test:
            rospy.set_param('/ground_navigation/size', 4.0)
        self.launch(['python3',str(scripts/'ground_navigation.py')], 'navigator')
        rospy.set_param('/segmented_mission/simulation_only',True)
        rospy.set_param('/segmented_mission/enable_air_segments',True)
        rospy.set_param('/segmented_mission/mission_file',str(self.root/'src/bringup/amphibious_bringup/config/sim/mission_hybrid_example.yaml'))
        mission = self.launch(['python3',str(scripts/'segmented_mission.py')], 'mission')
        self.wait(lambda:self.latest.get('hybrid',String()).data.startswith('GROUND_IDLE') and self.status('nav').get('state')=='IDLE',15,'mock feedback and ground ready')
        time.sleep(1)
        if self.exploration_test:
            self.exploration_checks()
            (self.logs/'exploration_result.json').write_text(json.dumps(dict(result='PASS',scope='ROS mock only; limited moving cloud, rolling map, no Gazebo/PX4',flight_calls=self.calls),indent=2))
            return
        self.send_ground((0.5,0))
        self.wait(lambda:self.status('nav').get('state')=='SUCCEEDED',15,'RViz goal -> planner -> tracker -> gateway -> mock motion')
        self.send_ground((0.9,0))
        self.wait(lambda:self.output[0]>0.02,5,'automatic ground output')
        message = TwistStamped()
        message.header.stamp,message.header.frame_id=rospy.Time.now(),'base_link'
        self.publishers['manual'].publish(message)
        self.wait(lambda:self.status('nav').get('state')=='CANCELED' and abs(self.output[0])<1e-6,3,'manual zero overrides and cancels autonomy')
        time.sleep(1.3)
        if abs(self.output[0])>1e-6:raise RuntimeError('Old auto goal replayed')
        response = rospy.ServiceProxy('/mission/start',Trigger)()
        if not response.success:raise RuntimeError(str(response))
        self.wait(lambda:self.status('mission').get('state')=='SUCCEEDED',65,'ground -> takeoff -> air -> land -> ground with MOCK flight')
        if self.armed:raise RuntimeError('Mission falsely finished while armed')
        if self.calls.count('takeoff')!=1 or self.calls.count('land')!=1:raise RuntimeError('Unexpected flight service calls')
        self.send_ground((2,0))
        self.wait(lambda:self.status('nav').get('state')=='ACTIVE',3,'new navigation accepted')
        self.cloud_enabled=False
        self.wait(lambda:self.status('nav').get('state')=='FAULT' and abs(self.output[0])<1e-6,3,'cloud timeout stops navigation')
        self.cloud_enabled=True
        time.sleep(1)
        response = rospy.ServiceProxy('/mission/start',Trigger)()
        if not response.success:raise RuntimeError(str(response))
        self.wait(lambda:self.status('nav').get('state')=='ACTIVE',4,'new mission ground segment')
        os.killpg(mission.pid,signal.SIGINT)
        mission.wait(timeout=5)
        self.processes.remove(mission)
        self.wait(lambda:self.status('nav').get('state')=='FAULT' and abs(self.output[0])<1e-6,3,'mission process exit revokes ground lease')
        filename = 'exploration_result.json' if self.exploration_test else 'result.json'
        (self.logs/filename).write_text(json.dumps(dict(result='PASS',scope='ROS mock only, no Gazebo/PX4 or actual flight',exploration=self.exploration_test,flight_calls=self.calls),indent=2))

    def exploration_checks(self):
        self.send_ground((4.0, 0))
        self.wait(lambda:self.status('nav').get('navigation_mode')=='EXPLORE',5,'far goal outside local window chooses observation frontier')
        self.wait(lambda:self.position[0]>2.0,35,'mock local observations expand with robot motion beyond initial map bounds')
        if self.status('nav').get('state')=='SUCCEEDED':
            raise RuntimeError('Frontier was incorrectly treated as final goal')
        self.wait(lambda:self.status('nav').get('state')=='SUCCEEDED',35,'rolling map exploration reaches original distant goal')
        if self.status('nav').get('completion')!='exact_goal':raise RuntimeError('Unexpected distant-goal completion')
        self.obstacle_point = (4.8, 0)
        time.sleep(0.5)
        self.send_ground(self.obstacle_point)
        self.wait(lambda:self.status('nav').get('state')=='ACTIVE' and self.status('nav').get('navigation_mode')=='APPROACH',5,'obstacle goal is replaced with safe reachable stand-off')
        self.wait(lambda:self.status('nav').get('state')=='SUCCEEDED',15,'stand-off convergence and stationary dwell')
        if self.status('nav').get('completion')!='obstacle_approach':raise RuntimeError('Approximate result not explicitly distinguished')
        if math.dist(self.position[:2],self.obstacle_point)<0.35:raise RuntimeError('Obstacle approached too closely')

    def close(self):
        self.alive=False
        if hasattr(self,'thread'):self.thread.join(timeout=2)
        for process in reversed(self.processes):
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM)
        for handle in self.handles:handle.close()


if __name__=='__main__':
    test=Smoke()
    try:test.execute()
    finally:test.close()
