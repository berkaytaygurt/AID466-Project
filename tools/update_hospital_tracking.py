#!/usr/bin/env python3
"""Upgrade the generated hospital into a left-turn following experiment."""
from pathlib import Path
import copy
import math
import xml.etree.ElementTree as E

PACKAGE = Path(__file__).resolve().parents[1]

def add(parent, tag, text=None, **attributes):
    item=E.SubElement(parent,tag,attributes)
    if text is not None:item.text=str(text)
    return item

def pose(parent, values):
    item=parent.find('pose')
    if item is None:item=E.SubElement(parent,'pose')
    item.text=' '.join(map(str,values))

def save(path, root):
    E.indent(root,space='  ')
    path.write_text('<?xml version="1.0"?>\n'+E.tostring(root,encoding='unicode')+'\n')

def update():
    path=PACKAGE/'worlds/hospital_world.world';root=E.parse(path).getroot();w=root.find('world')
    architecture=w.find("model[@name='hospital_architecture']/link")
    removed=['north_wall','north_protection_band','north_front_2','north_front_band_2',
             'north_front_3','north_front_band_3','north_partition_2','door_lintel_2',
             'door_frame_2_0','door_frame_2_1','blue_lane_-2.05','blue_lane_2.05']
    for element in list(architecture):
        name=element.get('name','')
        if name.removesuffix('_collision') in removed or name.startswith('extension_'):
            architecture.remove(element)
    oldsign=w.find("model[@name='ward103_sign']")
    if oldsign is not None:w.remove(oldsign)

    def box(name, center, size, color='0.91 0.94 0.95 1', collision=True, yaw=0):
        name='extension_'+name
        for tag in ['visual']+(['collision'] if collision else []):
            item=add(architecture,tag,name=name+('_collision' if tag=='collision' else ''))
            pose(item,[*center,0,0,yaw]);add(add(add(item,'geometry'),'box'),'size',' '.join(map(str,size)))
            if tag=='visual':
                material=add(item,'material');add(material,'ambient',color);add(material,'diffuse',color)

    teal='0.05 0.40 0.48 1';blue='0.10 0.42 0.65 1'
    box('north_main_wall',[10.9,7,1.45],[21.8,.16,2.9])
    box('north_main_band',[10.9,6.9,.95],[21.8,.04,.18],teal,False)
    box('north_front',[20.25,2.2,1.45],[2.9,.14,2.9])
    box('north_front_band',[20.25,2.1,.95],[2.9,.05,.18],teal,False)
    box('floor',[27.4,15,-.10],[11.2,16,.2],'0.73 0.80 0.81 1')
    box('corridor_surface',[24,15,.005],[4.4,16,.01],'0.85 0.89 0.90 1',False)
    box('left_wall',[21.8,15,1.45],[.16,16,2.9])
    box('left_band',[21.9,15,.95],[.04,16,.18],teal,False)
    box('end_wall',[27.4,23,1.45],[11.2,.16,2.9])
    box('room_back_wall',[33,15,1.45],[.16,16,2.9])
    box('room_partition',[29.6,15,1.45],[6.8,.14,2.9])
    for i,(lo,hi) in enumerate([(3,9),(10.5,18),(19.5,23)]):
        box(f'right_wall_{i}',[26.2,(lo+hi)/2,1.45],[.14,hi-lo,2.9])
        box(f'right_band_{i}',[26.1,(lo+hi)/2,.95],[.04,hi-lo,.18],teal,False)
    for y in [-2.05,2.05]:box('main_lane_'+str(y),[10.5,y,.014],[21,.10,.012],blue,False)
    for x in [21.95,26.05]:box('turn_lane_'+str(x),[x,13,.014],[.10,20,.012],blue,False)
    for radius in [.95,5.05]:
        for i in range(32):
            a=-math.pi/2+(i+.5)*math.pi/64
            box(f'arc_{radius}_{i}',[21+radius*math.cos(a),3+radius*math.sin(a),.014],
                [radius*math.pi/64+.004,.10,.012],blue,False,a+math.pi/2)
    for y in range(8,23):box('joint_y_'+str(y),[27.4,y,.013],[11.2,.008,.006],'0.63 0.70 0.72 1',False)
    for x in range(22,33):box('joint_x_'+str(x),[x,15,.013],[.008,16,.006],'0.63 0.70 0.72 1',False)

    for name,position in [('ward_bed_3',[29.3,12.2,.04,0,0,0]),
                          ('bedside_table_3',[30,13.6,.04,0,0,0]),
                          ('iv_stand_3',[28,12.9,.04,0,0,0])]:
        pose(w.find(f"include[name='{name}']"),position)
    robot=w.find("include[name='study_robot']")
    robot.find('static').text='false';pose(robot,[5.0,0,.02,0,0,0])
    actor=w.find("actor[@name='person']")
    for old in list(actor):
        if old.tag in ['script','plugin']:actor.remove(old)
    pose(actor,[8,0,1.075,math.pi/2,0,math.pi/2])
    script=add(actor,'script');add(script,'loop','false');add(script,'auto_start','true')
    plugin=add(actor,'plugin',name='hospital_actor',filename='libhospital_actor_plugin.so')
    add(add(plugin,'ros'),'namespace','/person');add(plugin,'speed','.6');add(plugin,'start_delay','3');add(plugin,'hip_height','1.075');add(plugin,'camera_eye_offset','.12');add(plugin,'camera_back_offset','.10');add(plugin,'camera_pitch','0.17453292519943295')
    route=add(plugin,'route');add(route,'point','8 0 0');add(route,'point','21 0 0')
    for i in range(1,49):
        a=-math.pi/2+i*math.pi/96
        add(route,'point',f'{21+3*math.cos(a):.8f} {3+3*math.sin(a):.8f} {a+math.pi/2:.8f}')
    add(route,'point',f'24 20 {math.pi/2}')

    def camera(name, position, topic, namespace, rate=5, fov=1.5):
        old=w.find(f"model[@name='{name}']")
        if old is not None:w.remove(old)
        model=add(w,'model',name=name);add(model,'static','true');pose(model,position)
        sensor=add(add(model,'link',name='camera_link'),'sensor',name='camera',type='camera')
        add(sensor,'always_on','true');add(sensor,'update_rate',rate)
        cam=add(sensor,'camera');add(cam,'horizontal_fov',fov)
        image=add(cam,'image');add(image,'width','1280');add(image,'height','720');add(image,'format','R8G8B8')
        clip=add(cam,'clip');add(clip,'near','.03');add(clip,'far','100')
        p=add(sensor,'plugin',name=name+'_ros',filename='libgazebo_ros_camera.so')
        ros=add(p,'ros');add(ros,'namespace',namespace)
        add(p,'camera_name',topic);add(p,'frame_name',name+'_frame')
    camera('person_camera_rig',[7.9,0,1.67,0,math.radians(10),math.pi],'rear_cam','/person',10,1.92)
    for name in ['hospital_overview_camera']:
        model=w.find(f"model[@name='{name}']");pose(model,[-8,-21,30,0,.72,.85])
        ros=model.find('.//plugin/ros')
        # Keep the hospital topic and provide the original project's overview camera name.
        for old in ros.findall('remapping'):ros.remove(old)
        add(ros,'remapping','/hospital/overview/image_raw:=/overview_cam/image_raw')
    pose(w.find('gui/camera'),[-8,-21,30,0,.72,.85])
    save(path,root)

    # Retain Fuel visuals while adding a planar dynamic base and collision hull.
    path=PACKAGE/'models/hospital_marble_hd2/model.sdf';r=E.parse(path).getroot();m=r.find('model')
    m.find('static').text='false';link=m.find('link')
    for old in list(link):
        if old.tag in ['inertial','collision','gravity']:link.remove(old)
    for old in m.findall('plugin'):m.remove(old)
    for v in link.findall('visual'):pose(v,[0,0,0,0,0,-math.pi/2])
    add(link,'gravity','false')
    inertia=add(link,'inertial');pose(inertia,[0,0,.25,0,0,0]);add(inertia,'mass','25')
    tensor=add(inertia,'inertia')
    for key,value in {'ixx':1.4,'iyy':2.2,'izz':2.8,'ixy':0,'ixz':0,'iyz':0}.items():add(tensor,key,value)
    for name,xyz,size in [('body',[0,0,.30],[1.04,.64,.34]),('gripper',[.60,0,.16],[.20,.36,.22]),('track_left',[0,.26,.075],[1.04,.15,.15]),('track_right',[0,-.26,.075],[1.04,.15,.15])]:
        col=add(link,'collision',name=name);pose(col,[*xyz,0,0,0]);add(add(add(col,'geometry'),'box'),'size',' '.join(map(str,size)))
    p=add(m,'plugin',name='hospital_planar_base',filename='libgazebo_ros_planar_move.so')
    ros=add(p,'ros');add(ros,'namespace','/robot');add(ros,'remapping','cmd_vel:=/cmd_vel')
    for key,value in {'update_rate':100,'publish_rate':50,'publish_odom':'true','publish_odom_tf':'false','odometry_frame':'world','robot_base_frame':'study_robot/base_link'}.items():add(p,key,value)
    save(path,r)
    print('Updated',PACKAGE/'worlds/hospital_world.world')

if __name__=='__main__':update()
