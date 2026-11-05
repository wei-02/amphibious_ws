#!/usr/bin/env python3
import argparse
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import time

import rospy
import yaml
from geometry_msgs.msg import TwistStamped, Twist
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State
from std_msgs.msg import String, Bool


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--execute-sitl', action='store_true')
    parser.add_argument('--lateral-friction', type=float, default=0.12)
    args = parser.parse_args()
    if not args.execute_sitl or not 0.02 <= args.lateral_friction <= 0.8:
        parser.error('Requires --execute-sitl and friction in [0.02, 0.8]; never run on hardware')
    for name in ('px4', 'gzserver'):
        if subprocess.run(['pgrep', '-x', name], stdout=subprocess.DEVNULL).returncode == 0:
            parser.error('Existing '+name+'; refusing duplicate simulation')
    root = Path('/home/uav1/amphibious_ws')
    directory = root/'logs'/('ground_turn_'+time.strftime('%Y%m%d_%H%M%S'))
    directory.mkdir(parents=True)
    config = yaml.safe_load((root/'src/description/amphibious_description/config/chassis.yaml').read_text())
    config['turn_lateral_friction'] = args.lateral_friction
    (directory/'chassis.yaml').write_text(yaml.safe_dump(config))
    launch_xml = """<launch>
      <include file="$(find amphibious_description)/launch/simulation.launch">
        <arg name="ground_drive" value="true"/>
        <arg name="ground_config" value="CONFIG"/>
        <arg name="gui" value="false"/>
        <arg name="world" value="$(find amphibious_description)/worlds/ground_test.world"/>
      </include>
      <node name="ground_control" pkg="amphibious_control" type="ground_control.py" required="true">
        <rosparam command="load" file="$(find amphibious_bringup)/config/common/ground_control.yaml"/>
      </node>
      <node name="mode_manager" pkg="amphibious_control" type="mode_manager.py" required="true">
        <rosparam command="load" file="$(find amphibious_bringup)/config/common/modes.yaml"/>
        <param name="flight_available" value="false"/>
      </node>
    </launch>"""
    (directory/'test.launch').write_text(launch_xml.replace('CONFIG',str(directory/'chassis.yaml')))
    handle = (directory/'roslaunch.log').open('w')
    launch = subprocess.Popen(['roslaunch',str(directory/'test.launch')],stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
    latest, rows = {}, []
    phase = 'startup'
    result = dict(result='INCOMPLETE',lateral_friction=args.lateral_friction,scope='actual Gazebo/PX4, ground only')
    def receive(message,name):
        latest[name] = (message,time.monotonic())
        if name == 'ground':
            pose = message.pose.pose
            quaternion = pose.orientation
            yaw = math.atan2(2*(quaternion.w*quaternion.z+quaternion.x*quaternion.y),1-2*(quaternion.y**2+quaternion.z**2))
            rows.append([phase,message.header.stamp.to_sec(),yaw,message.twist.twist.angular.z,
                         pose.position.x,pose.position.y,pose.position.z,
                         latest.get('assist',(Bool(),))[0].data,
                         latest.get('out',(Twist(),))[0].angular.z])
    def fresh(name,age=1):
        return name in latest and time.monotonic()-latest[name][1]<age
    publisher = None
    try:
        import rosgraph
        deadline = time.monotonic()+30
        while time.monotonic()<deadline:
            try:
                if rosgraph.Master('/turn_test').getParam('/use_sim_time'):
                    break
            except Exception:
                pass
            time.sleep(.2)
        rospy.init_node('ground_turn_sitl_test',disable_signals=True)
        subscribers = [rospy.Subscriber(topic,kind,receive,callback_args=name,queue_size=10) for topic,kind,name in (
            ('/ground/odom',Odometry,'ground'),('/ground/cmd_vel',Twist,'out'),
            ('/ground/turn_assist_active',Bool,'assist'),('/iris_0/mavros/state',State,'fcu'),
            ('/hybrid/status',String,'hybrid'))]
        publisher = rospy.Publisher('/ground/cmd_vel_manual',TwistStamped,queue_size=1)
        deadline=time.monotonic()+50
        while time.monotonic()<deadline:
            if fresh('fcu',2) and not latest['fcu'][0].armed and fresh('hybrid') and latest['hybrid'][0].data.startswith('GROUND_IDLE') and fresh('ground'):
                break
            time.sleep(.1)
        else:
            raise RuntimeError('Ground readiness timeout')
        def command(linear,angular):
            message=TwistStamped()
            message.header.stamp,message.header.frame_id=rospy.Time.now(),'base_link'
            message.twist.linear.x,message.twist.angular.z=linear,angular
            publisher.publish(message)
        for phase,linear,angular,duration in (
            ('left',0,.4,4),('command_timeout',0,0,1.5),('left_stop',0,0,2),('right',0,-.4,4),
            ('right_stop',0,0,2),('forward',.1,0,2),('final_stop',0,0,3)):
            sim_start,wall_start=rospy.Time.now().to_sec(),time.monotonic()
            while rospy.Time.now().to_sec()-sim_start<duration:
                if not fresh('fcu',2) or latest['fcu'][0].armed or not fresh('ground'):
                    raise RuntimeError('Feedback lost or unexpected arming')
                if time.monotonic()-wall_start>duration*5+5:
                    raise RuntimeError('Clock/phase timeout')
                if phase != 'command_timeout':
                    command(linear,angular)
                time.sleep(.05)
            print('COMPLETE '+phase,flush=True)
        metrics={}
        for name in ('left','right','command_timeout','left_stop','right_stop','final_stop'):
            selected=[row for row in rows if row[0]==name]
            steady=selected[len(selected)//2:]
            change=sum(math.atan2(math.sin(current[2]-previous[2]),math.cos(current[2]-previous[2])) for previous,current in zip(selected,selected[1:]))
            metrics[name]=dict(median_angular=statistics.median(row[3] for row in steady),yaw_change=change,
                               duration=selected[-1][1]-selected[0][1],assist_fraction=sum(row[7] for row in steady)/len(steady))
        for name in ('command_timeout','left_stop','right_stop','final_stop'):
            if abs(metrics[name]['median_angular']) > .03 or metrics[name]['assist_fraction'] != 0:
                raise RuntimeError('Stop did not settle or turn friction not restored: ' + name)
        forward = [row for row in rows if row[0] == 'forward']
        forward_distance = math.hypot(forward[-1][4] - forward[0][4], forward[-1][5] - forward[0][5])
        metrics['forward_displacement'] = forward_distance
        if forward_distance < .1 or any(row[7] for row in forward[len(forward)//2:]):
            raise RuntimeError('Straight traction or friction restoration failed')
        if args.lateral_friction<.8 and not (metrics['left']['median_angular']>.15 and metrics['right']['median_angular']<-.15):
            raise RuntimeError('Tuned turning too weak or wrong sign: '+str(metrics))
        result.update(result='PASS',metrics=metrics)
        print(json.dumps(metrics),flush=True)
    except Exception as error:
        result.update(result='FAIL',error=str(error))
        raise
    finally:
        if publisher is not None:
            for _ in range(5):
                message=TwistStamped();message.header.stamp,message.header.frame_id=rospy.Time.now(),'base_link'
                publisher.publish(message);time.sleep(.05)
        (directory/'result.json').write_text(json.dumps(result,indent=2))
        (directory/'samples.json').write_text(json.dumps(rows))
        if launch.poll() is None:
            os.killpg(launch.pid,signal.SIGINT)
            try:launch.wait(timeout=30)
            except subprocess.TimeoutExpired:os.killpg(launch.pid,signal.SIGTERM)
        handle.close()
        print('RESULT_DIRECTORY='+str(directory),flush=True)


if __name__=='__main__':
    main()
