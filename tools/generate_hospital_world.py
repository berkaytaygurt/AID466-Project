#!/usr/bin/env python3
"""Build the open-roof hospital preview, using locally cached Fuel assets."""
from pathlib import Path
import math
import xml.etree.ElementTree as E
from PIL import Image, ImageDraw, ImageFont

PACKAGE = Path(__file__).resolve().parents[1]
WORLD = PACKAGE / 'worlds/hospital_world.world'
if WORLD.exists():
    raise SystemExit(f'Refusing to overwrite existing world: {WORLD}')

WHITE = '0.91 0.94 0.95 1'
TEAL = '0.05 0.40 0.48 1'
BLUE = '0.10 0.42 0.65 1'
DARK = '0.13 0.21 0.26 1'
FLOOR = '0.73 0.80 0.81 1'


def sub(parent, tag, text=None, **attrs):
    child = E.SubElement(parent, tag, attrs)
    if text is not None:
        child.text = str(text)
    return child


def pose(parent, values):
    sub(parent, 'pose', ' '.join(str(v) for v in values))


root = E.Element('sdf', version='1.6')
w = sub(root, 'world', name='hospital')
sub(w, 'gravity', '0 0 -9.81')
physics = sub(w, 'physics', name='default_physics', type='ode')
sub(physics, 'max_step_size', '0.004')
sub(physics, 'real_time_update_rate', '250')
sub(physics, 'real_time_factor', '1')
scene = sub(w, 'scene')
sub(scene, 'ambient', '0.65 0.65 0.65 1')
sub(scene, 'background', '0.68 0.76 0.81 1')
sub(scene, 'shadows', 'false')
gui = sub(w, 'gui', fullscreen='0')
cam = sub(gui, 'camera', name='user_camera')
pose(cam, [-5, -17, 18, 0, 0.62, 0.68])
sub(cam, 'view_controller', 'orbit')

sun = sub(w, 'light', name='hospital_daylight', type='directional')
pose(sun, [0, 0, 15, 0, 0, 0])
sub(sun, 'diffuse', '0.8 0.82 0.85 1')
sub(sun, 'specular', '0.1 0.1 0.1 1')
sub(sun, 'direction', '-0.3 0.2 -1')
sub(sun, 'cast_shadows', 'false')

architecture = sub(w, 'model', name='hospital_architecture')
sub(architecture, 'static', 'true')
link = sub(architecture, 'link', name='structure')


def box(name, center, size, color, collision=True, yaw=0):
    visual = sub(link, 'visual', name=name)
    pose(visual, [*center, 0, 0, yaw])
    sub(sub(sub(visual, 'geometry'), 'box'), 'size', ' '.join(map(str, size)))
    mat = sub(visual, 'material')
    sub(mat, 'ambient', color)
    sub(mat, 'diffuse', color)
    sub(mat, 'specular', '0.08 0.08 0.08 1')
    if collision:
        col = sub(link, 'collision', name=name + '_collision')
        pose(col, [*center, 0, 0, yaw])
        sub(sub(sub(col, 'geometry'), 'box'), 'size', ' '.join(map(str, size)))


# A 28 x 14 m floor, a clear 4.4 m central corridor, and cutaway south side.
box('floor', [14, 0, -0.10], [28, 14, 0.2], FLOOR)
box('corridor_surface', [14, 0, 0.005], [28, 4.4, 0.01], '0.85 0.89 0.90 1', False)
for y in [-2.05, 2.05]:
    box('blue_lane_' + str(y), [14, y, 0.014], [28, 0.10, 0.012], BLUE, False)
for x in range(1, 28):
    box('floor_joint_x_' + str(x), [x, 0, 0.013], [0.008, 14, 0.006], '0.63 0.70 0.72 1', False)
for y in range(-6, 7):
    box('floor_joint_y_' + str(y), [14, y, 0.013], [28, 0.008, 0.006], '0.63 0.70 0.72 1', False)
box('north_wall', [14, 7, 1.45], [28, 0.16, 2.9], WHITE)
box('east_wall', [28, 0, 1.45], [0.16, 14, 2.9], WHITE)
box('west_reception_wall', [0, 4.6, 1.45], [0.16, 4.8, 2.9], WHITE)
box('cutaway_south_edge', [14, -7, 0.23], [28, 0.16, 0.46], WHITE)
box('north_protection_band', [14, 6.9, 0.95], [28, 0.04, 0.18], TEAL, False)
box('east_protection_band', [27.9, 0, 0.95], [0.04, 14, 0.18], TEAL, False)

# North room fronts with 1.6 m open doorways.
front_segments = [(7.3, 9.7), (11.3, 17.2), (18.8, 24.0), (25.6, 28)]
for i, (start, end) in enumerate(front_segments):
    box(f'north_front_{i}', [(start+end)/2, 2.2, 1.45], [end-start, 0.14, 2.9], WHITE)
    box(f'north_front_band_{i}', [(start+end)/2, 2.1, 0.95], [end-start, 0.05, 0.18], TEAL, False)
for i, x in enumerate([7.3, 15, 22]):
    box(f'north_partition_{i}', [x, 4.6, 1.45], [0.14, 4.8, 2.9], WHITE)
for i, x in enumerate([10.5, 18, 24.8]):
    box(f'door_lintel_{i}', [x, 2.2, 2.68], [1.6, 0.20, 0.44], TEAL)
    for j, dx in enumerate([-0.84, 0.84]):
        box(f'door_frame_{i}_{j}', [x+dx, 2.15, 1.2], [0.08, 0.20, 2.4], TEAL)

# South rooms are open toward the viewer, with low dividers for visibility.
for i, x in enumerate([7.3, 15, 22]):
    box(f'south_divider_{i}', [x, -4.6, 0.62], [0.14, 4.8, 1.24], WHITE)
for i, x in enumerate([10.5, 18.5, 25]):
    box(f'south_room_surface_{i}', [x, -4.65, 0.02], [5.7, 4.2, 0.012], '0.72 0.83 0.81 1', False)
box('waiting_surface', [3.5, -4.5, 0.022], [6.7, 4.5, 0.012], '0.73 0.81 0.87 1', False)
box('reception_surface', [3.5, 4.6, 0.022], [6.7, 4.5, 0.012], '0.72 0.83 0.81 1', False)

# A visible medical cross on the rear wall (neutral green wayfinding symbol).
box('cross_vertical', [3.8, 6.89, 2.12], [0.20, 0.04, 0.85], TEAL, False)
box('cross_horizontal', [3.8, 6.87, 2.12], [0.85, 0.04, 0.20], TEAL, False)


def include(model_folder, name, values):
    inc = sub(w, 'include')
    sub(inc, 'uri', 'model://' + model_folder)
    sub(inc, 'name', name)
    pose(inc, values)
    sub(inc, 'static', 'true')


# Reception + waiting area.
include('hospital_nurse_desk', 'reception_desk', [3.7, 4.2, 0.04, 0, 0, math.pi])
include('hospital_nurse', 'reception_nurse', [3.6, 5.6, 0.04, 0, 0, -math.pi/2])
for i, x in enumerate([1.5, 2.5, 3.5, 4.5, 5.5]):
    include('hospital_chair', f'waiting_chair_{i}', [x, -5.5, 0.04, 0, 0, math.pi])
include('hospital_cabinet', 'reception_supply_cabinet', [1.1, 6.55, 0.03, 0, 0, 0])

# Ward beds, tables and IV stands.
for i, (x, y, yaw) in enumerate([(11.3, 5.2, math.pi/2), (18.5, 5.2, math.pi/2),
                                (25, 5.2, math.pi/2), (11, -5.0, -math.pi/2),
                                (18.5, -5.0, -math.pi/2)]):
    include('hospital_bed', f'ward_bed_{i+1}', [x, y, 0.04, 0, 0, yaw])
    include('hospital_bedside_table', f'bedside_table_{i+1}', [x+1.3, y+0.3, 0.04, 0, 0, 0])
    include('hospital_iv_stand', f'iv_stand_{i+1}', [x-1.1, y+0.4, 0.04, 0, 0, 0])
include('hospital_xray', 'imaging_xray', [25, -4.6, 0.04, 0, 0, 0])
include('hospital_instrument_cart', 'imaging_cart', [26.4, -5.6, 0.04, 0, 0, 0])
include('hospital_instrument_cart', 'ward_cart', [14.3, 5.9, 0.04, 0, 0, 0])
include('hospital_cabinet', 'ward_supply_cabinet', [21.3, 6.6, 0.04, 0, 0, 0])
include('hospital_cabinet', 'imaging_supply_cabinet', [27.3, -6.1, 0.04, 0, 0, -math.pi/2])

# Requested robot: static visual asset; no driving or follower plugin is implied.
include('hospital_marble_hd2', 'study_robot', [5.5, -0.85, 0.04, 0, 0, -math.pi/2])

# Requested skeletal actor. The animated walk follows a rounded rectangular loop.
actor_source = E.parse(PACKAGE/'models/hospital_walking_actor/model.sdf').getroot().find('actor')
actor = sub(w, 'actor', name='person')
pose(actor, [0, 0, 0.04, 0, 0, 0])
for tag in ['skin', 'animation']:
    actor.append(E.fromstring(E.tostring(actor_source.find(tag))))
script = sub(actor, 'script')
sub(script, 'loop', 'true')
sub(script, 'delay_start', '1')
sub(script, 'auto_start', 'true')
trajectory = sub(script, 'trajectory', id='0', type='walking')
# At 0.8 m/s, with room for the static robot near the entrance.
for t, x, y, yaw in [(0,8,0.75,0), (15,20,0.75,0), (16.5,21,0, -math.pi/2),
                      (18,20,-0.75,math.pi), (33,8,-0.75,math.pi),
                      (34.5,7,0,math.pi/2), (36,8,0.75,2*math.pi)]:
    wp = sub(trajectory, 'waypoint')
    sub(wp, 'time', t)
    pose(wp, [x,y,0.04,0,0,yaw])

# Wayfinding textures, made specifically for this scene.
sign_dir=PACKAGE/'models/hospital_signage'
(sign_dir/'materials/textures').mkdir(parents=True,exist_ok=True)
(sign_dir/'materials/scripts').mkdir(parents=True,exist_ok=True)
(sign_dir/'model.config').write_text('<?xml version="1.0"?><model><name>Hospital signage</name><version>1.0</version><sdf version="1.6">model.sdf</sdf><description>Original wayfinding signs</description></model>\n')
(sign_dir/'model.sdf').write_text('<sdf version="1.6"><model name="hospital_signage"><static>true</static><link name="empty"/></model></sdf>\n')
font_path='/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
material=[]


def sign(name, title, subtitle, position, width=2.6, height=0.6):
    img=Image.new('RGB',(1300,300),(13,87,103))
    draw=ImageDraw.Draw(img)
    draw.rectangle((0,0,18,300),fill=(120,210,210))
    title_font=ImageFont.truetype(font_path,78)
    sub_font=ImageFont.truetype(font_path,32)
    draw.text((55,42),title,font=title_font,fill='white')
    draw.text((58,166),subtitle,font=sub_font,fill=(196,229,232))
    img.save(sign_dir/'materials/textures'/f'{name}.png')
    material.append(f'material Hospital/{name}\n{{\n technique {{ pass {{ lighting off\n texture_unit {{ texture {name}.png }}\n }} }}\n}}\n')
    m=sub(w,'model',name=name+'_sign');sub(m,'static','true');pose(m,[*position,math.pi/2,0,0])
    v=sub(sub(m,'link',name='panel'),'visual',name='face')
    plane=sub(sub(v,'geometry'),'plane');sub(plane,'normal','0 0 1');sub(plane,'size',f'{width} {height}')
    mat=sub(sub(v,'material'),'script');sub(mat,'uri','model://hospital_signage/materials/scripts');sub(mat,'uri','model://hospital_signage/materials/textures');sub(mat,'name','Hospital/'+name)


sign('reception','RECEPTION','INFORMATION  /  NURSES STATION',[3.8,6.87,1.2],3.4,0.78)
sign('ward101','WARD 101','PATIENT CARE',[10.5,2.075,2.66],1.5,0.36)
sign('ward102','WARD 102','PATIENT CARE',[18,2.075,2.66],1.5,0.36)
sign('ward103','WARD 103','PATIENT CARE',[24.8,2.075,2.66],1.5,0.36)
(sign_dir/'materials/scripts/hospital.material').write_text('\n'.join(material))


def camera_model(name, position, topic, width=1280, height=720, fov=1.35):
    m=sub(w,'model',name=name);sub(m,'static','true');pose(m,position)
    sensor=sub(sub(m,'link',name='camera_link'),'sensor',name=name,type='camera')
    sub(sensor,'always_on','true');sub(sensor,'update_rate','1')
    camera=sub(sensor,'camera');sub(camera,'horizontal_fov',fov)
    image=sub(camera,'image');sub(image,'width',width);sub(image,'height',height);sub(image,'format','R8G8B8')
    clip=sub(camera,'clip');sub(clip,'near','0.05');sub(clip,'far','100')
    plugin=sub(sensor,'plugin',name=name+'_ros',filename='libgazebo_ros_camera.so')
    ros=sub(plugin,'ros');sub(ros,'namespace','/hospital')
    sub(plugin,'camera_name',topic);sub(plugin,'frame_name',name+'_frame')


camera_model('hospital_overview_camera',[-5,-17,18,0,0.62,0.68],'overview')
camera_model('hospital_corridor_camera',[1,-1.3,1.8,0,0.04,0.03],'corridor')
E.indent(root,space='  ')
WORLD.write_text('<?xml version="1.0"?>\n<!-- Open-roof hospital preview. Fuel asset credits: HOSPITAL_ASSETS.md. -->\n'+E.tostring(root,encoding='unicode')+'\n')
from update_hospital_tracking import update
update()
print(WORLD)
