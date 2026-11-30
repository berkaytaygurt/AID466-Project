#!/usr/bin/env python3
"""Run one hospital mission and independently measure the tracking error."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Float64


def heading(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def centreline_error(x,y):
    straight=math.hypot(x-max(0,min(21,x)),y)
    vertical=math.hypot(x-24,y-max(3,min(20,y)))
    theta=max(-math.pi/2,min(0,math.atan2(y-3,x-21)))
    corner=math.hypot(x-21-3*math.cos(theta),y-3-3*math.sin(theta))
    return min(straight,vertical,corner)


parser=argparse.ArgumentParser()
parser.add_argument('--gap',type=float,required=True,choices=[0.6,1.2,2.0])
parser.add_argument('--mode',choices=['path','direct'],default='path')
parser.add_argument('--timeout',type=float,default=240)
parser.add_argument('--camera-traffic',action='store_true')
args=parser.parse_args()
output=Path.home()/'ros2_ws/results/hospital_tracking'/(f'gap_{args.gap:.1f}'+('_direct' if args.mode=='direct' else ''))
output.mkdir(parents=True,exist_ok=True)
log=(output/'launch.log').open('w')
world=Path.home()/'ros2_ws/src/following_study/worlds/hospital_world.world'
process=subprocess.Popen(['ros2','launch','following_study','simulation.launch.py',
                          'gui:=false',f'world:={world}',f'target_gap:={args.gap}',f'follow_mode:={args.mode}'],
                         stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
rclpy.init()
node=Node('hospital_tracking_verification',parameter_overrides=[Parameter('use_sim_time',value=True)])
latest={}; received={}; cameras={}; rows=[]; end_since=None; last_sample=-1; completed=False
def receive_message(message, name):
    latest[name]=message
    received[name]=received.get(name,0)+1


for name,topic,kind in [('person','/person/odom',Odometry),('robot','/robot/odom',Odometry),('reported_gap','/follower/gap',Float64)]:
    node.create_subscription(kind,topic,lambda m,n=name:receive_message(m,n),10)
if args.camera_traffic:
    for camera,topic in [('rear','/person/rear_cam/image_raw'),('overview','/overview_cam/image_raw')]:
        def receive_image(message, name=camera):
            cameras[name]=cameras.get(name,0)+1
        node.create_subscription(Image,topic,receive_image,1)
deadline=time.monotonic()+args.timeout
try:
    while time.monotonic()<deadline and process.poll() is None:
        rclpy.spin_once(node,timeout_sec=.05)
        now=node.get_clock().now().nanoseconds*1e-9
        if 'person' not in latest or 'robot' not in latest or now-last_sample<.10:
            continue
        p,r=latest['person'],latest['robot'];pp=p.pose.pose.position;rp=r.pose.pose.position
        person_stamp=p.header.stamp.sec+p.header.stamp.nanosec*1e-9
        robot_stamp=r.header.stamp.sec+r.header.stamp.nanosec*1e-9
        # Do not compare an old person pose with a new robot pose under camera load.
        if abs(person_stamp-robot_stamp)>.025 or now-max(person_stamp,robot_stamp)>.10:
            continue
        last_sample=now
        gap=math.hypot(pp.x-rp.x,pp.y-rp.y)-.70-.225
        cross=centreline_error(rp.x,rp.y)
        rows.append([now,pp.x,pp.y,heading(p.pose.pose.orientation),p.twist.twist.linear.x,
                     rp.x,rp.y,heading(r.pose.pose.orientation),r.twist.twist.linear.x,
                     gap,gap-args.gap,cross,latest.get('reported_gap',Float64(data=float('nan'))).data,person_stamp,robot_stamp])
        if pp.y>=19.99 and abs(gap-args.gap)<.025 and abs(r.twist.twist.linear.x)<.05:
            if end_since is None:end_since=now
            if now-end_since>2:completed=True;break
        else:end_since=None
finally:
    try:
        os.killpg(process.pid,signal.SIGINT);process.wait(timeout=12)
    except (ProcessLookupError,subprocess.TimeoutExpired):
        if process.poll() is None:os.killpg(process.pid,signal.SIGKILL);process.wait()
    log.close();node.destroy_node();rclpy.shutdown()
with (output/'trace.csv').open('w') as f:
    writer=csv.writer(f);writer.writerow(['sim_time','person_x','person_y','person_yaw','person_speed',
          'robot_x','robot_y','robot_yaw','robot_speed','measured_gap','gap_error','cross_track','reported_gap','person_stamp','robot_stamp']);writer.writerows(rows)
result={'target_gap':args.gap,'follow_mode':args.mode,'mission_completed':completed,'samples':len(rows),'camera_messages':cameras,
        'received_report_messages':received.get('reported_gap',0),
        'reported_gap_comparison_is_diagnostic':True}
if rows:
    a=np.array(rows)
    phases={'straight':(a[:,1]>12)&(a[:,2]<.05),
            'turn':(a[:,2]>.05)&(a[:,2]<7),
            'second_corridor':(a[:,2]>8)&(a[:,4]>.1)}
    for name,mask in phases.items():
        result[name]={'samples':int(mask.sum()),'rmse':float(np.sqrt(np.mean(a[mask,10]**2))) if mask.any() else None,
                      'max_abs_error':float(np.max(np.abs(a[mask,10]))) if mask.any() else None}
    # Float64 gap reports have no timestamp. Keep instantaneous agreement as a
    # diagnostic, not a same-time assertion. Acceptance uses synchronized odometry.
    result.update(final_gap=float(a[-1,9]),person_final_xy=a[-1,1:3].tolist(),robot_final_xy=a[-1,5:7].tolist(),
                  max_cross_track=float(np.max(a[:,11])),
                  reported_gap_agrees=bool(np.nanmax(np.abs(a[1:,9]-a[1:,12]))<.15))
    result['passed']=bool(completed and all(p['samples']>10 and p['max_abs_error']<.15 for p in (result[k] for k in phases))
                          # Direct mode cuts the corner by design; path deviation is only reported.
                          and (args.mode=='direct' or result['max_cross_track']<.35) and abs(result['final_gap']-args.gap)<.04
                          and result['received_report_messages']>0 and bool(np.isfinite(a[-1,12]))
                          and (not args.camera_traffic or all(cameras.get(c,0)>5 for c in ['rear','overview'])))
else:result['passed']=False
(output/'metrics.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2),flush=True)
raise SystemExit(0 if result['passed'] else 1)
