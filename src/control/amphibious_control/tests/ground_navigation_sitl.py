#!/usr/bin/env python3
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rospy
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--execute-sitl', action='store_true')
    args = parser.parse_args()
    if not args.execute_sitl:
        parser.error('Explicit --execute-sitl required; never run on hardware')
    for name in ('px4', 'gzserver'):
        if subprocess.run(['pgrep', '-x', name], stdout=subprocess.DEVNULL).returncode == 0:
            parser.error('Existing ' + name + '; stop previous simulation first')
    root = Path('/home/uav1/amphibious_ws')
    directory = root/'logs'/('ground_navigation_' + time.strftime('%Y%m%d_%H%M%S'))
    directory.mkdir(parents=True)
    handle = (directory/'roslaunch.log').open('w')
    launch = subprocess.Popen(['roslaunch', 'amphibious_bringup', 'hybrid_navigation_sim.launch', 'gui:=false', 'rviz:=false', 'known_start_radius:=0.9'],
                              stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
    latest, samples, events = {}, [], []
    result = {'result':'INCOMPLETE','scope':'Gazebo/PX4 ground only; no takeoff requested'}
    def receive(message, name):
        latest[name] = (message, time.monotonic())
        if name == 'truth':
            position = message.pose.pose.position
            samples.append([rospy.Time.now().to_sec(), position.x, position.y, position.z])
    def status(name):
        return json.loads(latest[name][0].data) if name in latest else {}
    def wait(predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if launch.poll() is not None:
                raise RuntimeError('Launch exited')
            if 'fcu' in latest and latest['fcu'][0].armed:
                raise RuntimeError('Unexpected arming in ground-only test')
            if 'mission' in latest and status('mission').get('state') == 'FAULT':
                raise RuntimeError('Mission failed: ' + str(status('mission')))
            if predicate():
                events.append(label)
                print('PASS '+label,flush=True)
                return
            time.sleep(0.05)
        raise RuntimeError('Timeout '+label+': '+str({name:entry[0].data for name,entry in latest.items() if hasattr(entry[0],'data')}))
    try:
        import rosgraph
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            try:
                if rosgraph.Master('/ground_navigation_sitl').getParam('/use_sim_time'):
                    break
            except Exception:
                pass
            time.sleep(0.2)
        rospy.init_node('ground_navigation_sitl',disable_signals=True)
        subscribers = [rospy.Subscriber(topic,kind,receive,callback_args=name,queue_size=1) for topic,kind,name in (
            ('/ground_nav/status',String,'nav'),('/mission/status',String,'mission'),('/hybrid/status',String,'hybrid'),
            ('/ground/odom',Odometry,'truth'),('/Odometry',Odometry,'lio'),('/iris_0/mavros/state',State,'fcu'))]
        wait(lambda:status('nav').get('free_cells',0)>0 and 'hybrid' in latest and latest['hybrid'][0].data.startswith('GROUND_IDLE') and 'truth' in latest,55,'LIO and traversability ready')
        before = latest['truth'][0].pose.pose.position
        origin = (before.x,before.y)
        rospy.wait_for_service('/mission/start',timeout=5)
        response=rospy.ServiceProxy('/mission/start',Trigger)()
        if not response.success:raise RuntimeError(str(response))
        wait(lambda:status('mission').get('state')=='SUCCEEDED',100,'two automatic ground segments')
        after=latest['truth'][0].pose.pose.position
        distance=math.dist(origin,(after.x,after.y))
        if distance < 0.05:
            raise RuntimeError('Localization reached targets but actual model movement <0.05 m: '+str(distance))
        result.update(result='PASS',ground_displacement=distance,final_mission=status('mission'))
        print('PASS physical ground displacement %.4f m'%distance,flush=True)
    except Exception as error:
        result.update(result='FAIL',error=str(error))
        raise
    finally:
        result['events']=events
        (directory/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        (directory/'truth.csv').write_text('\n'.join(','.join(str(value) for value in row) for row in samples))
        if launch.poll() is None:
            os.killpg(launch.pid,signal.SIGINT)
            try:launch.wait(timeout=30)
            except subprocess.TimeoutExpired:os.killpg(launch.pid,signal.SIGTERM)
        handle.close()
        print('RESULT_DIRECTORY='+str(directory),flush=True)


if __name__=='__main__':
    main()
