#!/usr/bin/env python3
"""worlds/hospital_world.world dosyasından "yaşayan hastane" sahnelerini üretir.

hospital_story.world (anket videoları) üç olayı tek rotada birleştirir:
1. Bir hemşire önünde yatak iterek kişinin önünden geçer; kişi durup yol verir.
2. Karşıdan biri gelir; kişi sağa geçip yol verir.
3. Köşe dönülür.
Kişi ara ara arkaya bakar. hospital_story_surekli.world aynı sahnedir, ama kişi hep arkaya bakar.

Ana sahne değişmez. Üretilenler:
- models/hospital_life: kıyafet renkleri değiştirilmiş insanlar ve yeni tabelalar
- hospital_cameras.world (mesafe ve takip yolu videoları): koridorda yürüyen insanlar,
  tabelalar ve eşyalar. Hiç kimse kişi ile robotun arasına girmez.
- hospital_people.world (yol verme videoları): aynı hastane + araya giren hemşire
- hospital_story.world ve hospital_lidar.world: robot bir çanta ve küçük bir kutu taşır
  (models/hospital_marble_hd2_cargo). Kişinin gözündeki kamera 90 derece geniştir ve 34 derece
  aşağı bakar (STORY_CAMERA); diğer sahnelerde 110 derece ve 30 derecedir.
- hospital_lidar.world: hospital_story.world ile aynı sahne, ama robotta LiDAR vardır
  (models/hospital_marble_hd2_lidar). Gazebo'daki yürüyen insanların çarpışma gövdesi
  olmadığı için LiDAR onları göremez. Bu sahnede her insanı görünmez bir silindir izler;
  silindir yalnız LiDAR içindir, robotu itmez. Diğer sahneler değişmez.

Bütün sahnelerde kişi ara ara omzunun üstünden arkaya bakar (glances) ve dışarıdan çeken
bir kamera vardır (third_person_rig, /third_person/cam/image_raw). Yayalar, takip edilen
kişi tetik noktasına gelince yürümeye başlar; bu yüzden her koşuda aynı hareketi yapar.
Yeni dosyaların kurulması için betikten sonra paketi yeniden derleyin.
"""
import copy
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
WORLDS = ROOT / 'worlds'
LIFE = ROOT / 'models' / 'hospital_life'
WALK = ROOT / 'models' / 'hospital_walking_actor' / 'meshes' / 'walk.dae'
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
HALF_PI = 1.5707963267948966

# Kişinin tamamen arkaya baktığı rota aralıkları (m). Rota x=8'de başlar; 0,6 m/s'de
# dönüşün başındaki ve sonundaki 0,6 m'lik baş hareketi birer saniye sürer.
STRAIGHT = [(22.8, 25.8), (28.2, 31.2)]                   # ikinci düz koridor (mesafe)
GLANCES_CAMERAS = [(9.6, 12.0), (14.6, 19.0)] + STRAIGHT  # köşe dönüşü (takip yolu)
GLANCES_PEOPLE = [(8.0, 12.9), (16.2, 18.0)] + STRAIGHT   # araya giren hemşire ve köşe

# Görünüm: (üst, alt, ten, ayakkabı) renkleri. 'person' takip edilen kişidir.
LOOKS = {
    'person': ('0.098 0.255 0.075', '0.057 0.092 0.351', '0.80 0.55 0.39', '0.16 0.08 0.04'),
    'doctor': ('0.85 0.88 0.90', '0.75 0.78 0.80', '0.80 0.55 0.39', '0.16 0.08 0.04'),
    'nurse': ('0.08 0.42 0.58', '0.08 0.42 0.58', '0.88 0.66 0.52', '0.55 0.57 0.60'),
    'nurse_green': ('0.16 0.50 0.38', '0.16 0.50 0.38', '0.50 0.32 0.20', '0.55 0.57 0.60'),
    'patient': ('0.58 0.72 0.86', '0.58 0.72 0.86', '0.86 0.64 0.50', '0.10 0.18 0.42'),
    'visitor': ('0.48 0.08 0.08', '0.10 0.10 0.12', '0.62 0.40 0.26', '0.03 0.03 0.03'),
}

# ad, görünüm, hız, tetik noktası, rota. Yan şerit (koridor ortasından 1,1 m) robotun
# yol verme bandının (0,85 m) dışındadır.
BACKGROUND = [
    ('oncoming_doctor', 'doctor', 0.7, '14.0 0', [(20.5, -1.45), (5.0, -1.45)]),
    ('visitor_behind', 'visitor', 0.8, '24 7.5', [(27.0, 1.5), (20.0, 1.3)]),
    ('oncoming_patient', 'patient', 0.7, '24 5.5', [(25.1, 19.5), (25.1, 4.0)]),
    # Robotun önü kapı hizasını geçtikten sonra odadan çıkar.
    ('nurse_from_ward', 'nurse_green', 0.8, '24 13.0', [(27.5, 9.75), (25.1, 9.75), (25.1, 3.5)]),
]
CROSSING = [('crossing_person', 'nurse', 0.8, '17.4 0', [(18.0, -3.0), (18.0, 3.2)])]

# --- Hikâye sahnesi (45 s) ---
STORY_SPEED, STORY_HEAD_TURN = 0.8, 0.8     # m/s ve m (baş dönüşü 1 s sürer)
# Kişi x=4'ten başlar. Sağa geçiş: SHIFT_OUT boyunca y=-1'e iner, SHIFT_BACK boyunca döner.
SHIFT_OUT, SHIFT_BACK, SHIFT = (12.4, 15.0), (17.8, 20.4), -1.0
PAUSE_AT, PAUSE_TIME = (9.2, 0.0), 3.2      # yatak iten hemşireye yol verme
# Tamamen arkaya bakılan yerler (başlangıç ve bitiş konumu)
STORY_GLANCES = [((7.7, 0), (8.2, 0)), ((10.8, 0), (12.2, 0)), ((16.2, SHIFT), (19.6, None)),
                 ('turn', 1.6, 5.0), ((24, 8.6), (24, 17.0))]
STORY_PEOPLE = [
    ('front_person', 'nurse_green', 0.75, '6.5 0', [(10.5, -4.5), (10.5, 3.2)]),
    ('meeting_doctor', 'doctor', 0.7, '11.6 0', [(22.3, 0.0), (5.0, 0.0)]),
    BACKGROUND[1], BACKGROUND[2],            # arkadaki ziyaretçi ve karşıdan gelen hasta
]

# --- Hikâye sahnesinde kişinin gözündeki kamera: yatay açı ve aşağı eğim (derece) ---
STORY_CAMERA = (90, 34)

# --- LiDAR ---
ROBOT_URI = '<uri>model://hospital_marble_hd2</uri>'
CARGO_URI = '<uri>model://hospital_marble_hd2_cargo</uri>'
LIDAR_X, LIDAR_Z = 0.30, 0.55               # robot gövdesine göre LiDAR'ın yeri (m)
LIDAR_DECK = 0.29                           # LiDAR'ın altındaki gövdenin üst yüzeyi (m)
PERSON_RADIUS = 0.225                       # hospital_follower.py ile aynı

# Bir insanla birlikte hareket eden eşyalar (yalnız hikâye sahneleri):
# ad, model, insan, önünde (m), solunda (m), yön farkı (rad)
CARRIED = [
    ('pushed_bed', 'hospital_bed', 'front_person', 1.45, 0.0, 0.0),        # hemşirenin ittiği yatak
    ('patient_iv_stand', 'hospital_iv_stand', 'oncoming_patient', 0.15, -0.38, 0.0),
]

# ad, başlık, alt başlık, x, y, z, yön (0: -y, pi/2: +x, pi: +y, -pi/2: -x yönüne bakar)
SIGNS = [
    ('ward103_wall', 'WARD 103', 'PATIENT CARE', 26.11, 7.9, 1.95, -HALF_PI),
    ('laboratory_wall', 'LABORATORY', 'BLOOD TESTS', 26.11, 12.9, 1.95, -HALF_PI),
    ('icu_wall', 'INTENSIVE CARE', 'QUIET PLEASE', 21.90, 14.5, 1.95, HALF_PI),
    ('radiology_wall', 'RADIOLOGY', 'X-RAY / IMAGING', 21.90, 9.2, 1.95, HALF_PI),
    ('ward104_north', 'WARD 104', 'PATIENT CARE', 25.45, 11.6, 2.35, 2 * HALF_PI),
    ('ward104_south', 'WARD 104', 'PATIENT CARE', 25.45, 11.59, 2.35, 0.0),
    ('emergency_north', 'EMERGENCY', 'FOLLOW THE BLUE LINE', 25.45, 5.6, 2.35, 2 * HALF_PI),
    ('emergency_south', 'EMERGENCY', 'FOLLOW THE BLUE LINE', 25.45, 5.59, 2.35, 0.0),
]

# ad, model, x, y, yön. Dış kamera sol duvarın yakınından (x=22,4) 2,1 m yükseklikte
# geçtiği için uzun eşyalar sağ duvardadır.
PROPS = [
    ('corridor_chair_0', 'hospital_chair', 25.78, 12.2, -HALF_PI),
    ('corridor_chair_1', 'hospital_chair', 25.78, 12.95, -HALF_PI),
    ('corridor_chair_2', 'hospital_chair', 25.78, 13.7, -HALF_PI),
    ('corridor_nurse', 'hospital_nurse', 25.78, 14.7, 2 * HALF_PI),
    ('corridor_iv', 'hospital_iv_stand', 25.85, 6.9, 0.0),
    ('corridor_cart', 'hospital_instrument_cart', 25.78, 16.2, 0.0),
    ('corridor_bed', 'hospital_bed', 22.50, 11.8, HALF_PI),
    ('corridor_bed_2', 'hospital_bed', 22.50, 5.6, HALF_PI),
]

ACTOR = '''    <actor name="{name}">
      <pose>{x} {y} 1.075 1.5707963267948966 0 0</pose>
      <skin>
        <filename>model://hospital_life/meshes/{look}.dae</filename>
        <scale>1.0</scale>
      </skin>
      <animation name="walking">
        <filename>model://hospital_walking_actor/meshes/walk.dae</filename>
        <scale>1.000000</scale>
        <interpolate_x>true</interpolate_x>
      </animation>
      <script>
        <loop>false</loop>
        <auto_start>true</auto_start>
      </script>
      <plugin name="{name}_plugin" filename="libpedestrian_plugin.so">
        <speed>{speed}</speed>
        <trigger>{trigger}</trigger>
        <route>
{points}
        </route>
      </plugin>
    </actor>
'''

SIGN = '''    <model name="{name}_sign">
      <static>true</static>
      <pose>{x} {y} {z} 1.5707963267948966 0 {yaw}</pose>
      <link name="panel">
        <visual name="face">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>1.3 0.3</size>
            </plane>
          </geometry>
          <material>
            <script>
              <uri>model://hospital_life/materials/scripts</uri>
              <uri>model://hospital_life/materials/textures</uri>
              <name>HospitalLife/{texture}</name>
            </script>
          </material>
        </visual>
      </link>
    </model>
'''

PROP = '''    <include>
      <name>{name}</name>
      <uri>model://{model}</uri>
      <pose>{x} {y} 0.04 0 0 {yaw}</pose>
    </include>
'''

RIG = '''    <model name="third_person_rig">
      <static>true</static>
      <pose>10.5 1.6 2.1 0 0.3 3.141592653589793</pose>
      <link name="camera_link">
        <sensor name="third_camera" type="camera">
          <always_on>true</always_on>
          <update_rate>25</update_rate>
          <camera>
            <horizontal_fov>1.5</horizontal_fov>
            <image>
              <width>1280</width>
              <height>720</height>
              <format>R8G8B8</format>
            </image>
            <clip>
              <near>.05</near>
              <far>100</far>
            </clip>
          </camera>
          <plugin name="third_person_rig_ros" filename="libgazebo_ros_camera.so">
            <ros>
              <namespace>/third_person</namespace>
            </ros>
            <camera_name>cam</camera_name>
            <frame_name>third_person_rig_frame</frame_name>
          </plugin>
        </sensor>
      </link>
    </model>
'''


LIDAR = '''      <visual name="lidar_visual">
        <pose>{x} 0 {z} 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.05</radius>
            <length>0.07</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.05 0.05 0.05 1</ambient>
          <diffuse>0.08 0.08 0.08 1</diffuse>
        </material>
      </visual>
      <visual name="lidar_mount">
        <pose>{x} 0 {mount_z} 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.025</radius>
            <length>{mount_len}</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.3 0.3 0.3 1</ambient>
          <diffuse>0.4 0.4 0.4 1</diffuse>
        </material>
      </visual>
      <sensor name="lidar" type="ray">
        <pose>{x} 0 {z} 0 0 0</pose>
        <always_on>true</always_on>
        <update_rate>10</update_rate>
        <ray>
          <scan>
            <horizontal>
              <samples>720</samples>
              <resolution>1</resolution>
              <min_angle>-3.14159</min_angle>
              <max_angle>3.14159</max_angle>
            </horizontal>
          </scan>
          <range>
            <min>0.12</min>
            <max>12</max>
            <resolution>0.01</resolution>
          </range>
          <noise>
            <type>gaussian</type>
            <mean>0</mean>
            <stddev>0.01</stddev>
          </noise>
        </ray>
        <plugin name="lidar_ros" filename="libgazebo_ros_ray_sensor.so">
          <ros>
            <remapping>~/out:=/scan</remapping>
          </ros>
          <output_type>sensor_msgs/LaserScan</output_type>
          <frame_name>lidar</frame_name>
        </plugin>
      </sensor>
'''

CARGO = '''      <visual name="cargo_bag">
        <pose>-0.08 -0.06 0.50 0 1.5707963267948966 0</pose>
        <geometry>
          <cylinder>
            <radius>0.11</radius>
            <length>0.36</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.10 0.18 0.36 1</ambient>
          <diffuse>0.12 0.22 0.45 1</diffuse>
        </material>
      </visual>
      <visual name="cargo_bag_handle">
        <pose>-0.08 -0.06 0.615 0 0 0</pose>
        <geometry>
          <box>
            <size>0.18 0.035 0.02</size>
          </box>
        </geometry>
        <material>
          <ambient>0.05 0.05 0.06 1</ambient>
          <diffuse>0.07 0.07 0.08 1</diffuse>
        </material>
      </visual>
      <visual name="cargo_box">
        <pose>-0.10 0.16 0.45 0 0 0</pose>
        <geometry>
          <box>
            <size>0.20 0.15 0.12</size>
          </box>
        </geometry>
        <material>
          <ambient>0.80 0.72 0.55 1</ambient>
          <diffuse>0.85 0.77 0.60 1</diffuse>
        </material>
      </visual>
'''

LIDAR_BODY = '''    <model name="{name}_lidar_body">
      <static>true</static>
      <pose>{x} {y} 0.9 0 0 0</pose>
      <link name="body">
        <collision name="cylinder">
          <geometry>
            <cylinder>
              <radius>{radius}</radius>
              <length>1.7</length>
            </cylinder>
          </geometry>
          <surface>
            <contact>
              <collide_without_contact>true</collide_without_contact>
            </contact>
          </surface>
        </collision>
      </link>
      <plugin name="{name}_lidar_body_plugin" filename="liblidar_body_plugin.so">
        <actor>{name}</actor>
      </plugin>
    </model>
'''


def carried(people):
    """CARRIED eşyalarını, sahibi olan insanın başlangıç yerine göre model olarak yazar."""
    rows = {p[0]: p[4] for p in people}
    out = ''
    for name, model, owner, ahead, left, turn in CARRIED:
        if owner not in rows:
            continue
        (x0, y0), (x1, y1) = rows[owner][:2]
        h = math.atan2(y1 - y0, x1 - x0)
        x = x0 + ahead * math.cos(h) - left * math.sin(h)
        y = y0 + ahead * math.sin(h) + left * math.cos(h)
        sdf = (ROOT / 'models' / model / 'model.sdf').read_text(encoding='utf-8')
        link = re.search(r'<link .*?</link>', sdf, re.S).group(0)
        out += (f'    <model name="{name}">\n      <static>true</static>\n'
                f'      <pose>{x:.3f} {y:.3f} 0 0 0 {h + turn:.6f}</pose>\n      {link}\n'
                f'      <plugin name="{name}_attach" filename="libattach_plugin.so">\n'
                f'        <actor>{owner}</actor>\n        <forward>{ahead}</forward>\n'
                f'        <left>{left}</left>\n        <yaw>{turn}</yaw>\n      </plugin>\n    </model>\n')
    return out


def write_text(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)


def recolor(dae, effect, rgb):
    """Collada dosyasında bir malzemenin gölge (ambient) ve ışık (diffuse) rengini değiştirir."""
    block = re.search(r'<effect id="%s".*?</effect>' % effect, dae, re.S)
    if not block:
        raise SystemExit(f'{WALK.name} içinde {effect} bulunamadı')
    new, count = re.subn(r'(<color sid="(?:ambient|diffuse)">)[^<]*(</color>)',
                         lambda m: f'{m.group(1)}{rgb} 1{m.group(2)}', block.group(0))
    if count != 2:
        raise SystemExit(f'{effect}: ambient ve diffuse renkleri beklenirken {count} renk bulundu')
    return dae[:block.start()] + new + dae[block.end():]


def add_shoes(dae):
    """Modelin ten renkli ayaklarını ayrı bir "shoe" malzemesine taşır ve ayakkabı gibi yuvarlar.

    Modelde z ekseni yukarıdır ve pantolon z=-0,73'te biter. Ellerin hepsi z>0,4 olduğundan
    z<-0,5'teki ten yüzeyleri yalnız ayaklardır. Köşe sayısı ve sırası değişmediği için
    iskelet ağırlıkları ve yürüme hareketi aynı kalır.
    """
    uri = 'http://www.collada.org/2005/11/COLLADASchema'
    ET.register_namespace('', uri)
    n = '{%s}' % uri
    root = ET.fromstring(dae)
    mesh = next(root.iter(n + 'mesh'))
    sources = {e.get('id'): e for e in mesh.findall(n + 'source')}
    skin = next(e for e in mesh.findall(n + 'polylist') if e.get('material') == 'skin-mat')
    inputs = {e.get('semantic'): e for e in skin.findall(n + 'input')}
    stride = 1 + max(int(e.get('offset')) for e in skin.findall(n + 'input'))
    v_at, n_at = int(inputs['VERTEX'].get('offset')), int(inputs['NORMAL'].get('offset'))
    position = next(e for e in mesh.find(n + 'vertices') if e.get('semantic') == 'POSITION')
    p_array = sources[position.get('source')[1:]].find(n + 'float_array')
    n_source = sources[inputs['NORMAL'].get('source')[1:]]
    n_array = n_source.find(n + 'float_array')
    points = np.array(p_array.text.split(), float).reshape(-1, 3)
    corners = np.array(skin.find(n + 'p').text.split(), int).reshape(-1, stride)
    counts = [int(c) for c in skin.find(n + 'vcount').text.split()]

    body, shoes, at = [], [], 0
    for count in counts:
        face = corners[at:at + count]
        (shoes if points[face[:, v_at], 2].mean() < -0.5 else body).append(face)
        at += count
    if not shoes or not body:
        raise SystemExit('Ayak yüzeyleri bulunamadı')

    # Parmak aralarını yumuşat; bileğe yaklaştıkça etkiyi azalt, tabanı aşağı indirme.
    used = sorted({int(v) for face in shoes for v in face[:, v_at]})
    near = {v: set() for v in used}
    for face in shoes:
        ids = face[:, v_at]
        for i, v in enumerate(ids):
            near[int(v)].update((int(ids[i - 1]), int(ids[(i + 1) % len(ids)])))
    floor = points[used, 2].min()
    weight = {v: float(np.clip((-0.77 - points[v, 2]) / 0.03, 0, 1)) for v in used}
    for _ in range(12):
        mean = {v: points[sorted(near[v])].mean(axis=0) for v in used}
        for v in used:
            points[v] += 0.6 * weight[v] * (mean[v] - points[v])

    def vertex_normals():
        normals = {v: np.zeros(3) for v in used}
        for face in shoes:
            ids = face[:, v_at]
            q = points[ids]
            normal = sum(np.cross(q[i] - q[0], q[i + 1] - q[0]) for i in range(1, len(q) - 1))
            for v in ids:
                normals[int(v)] += normal
        return {v: k / max(np.linalg.norm(k), 1e-12) for v, k in normals.items()}

    for v, normal in vertex_normals().items():
        points[v] += 0.010 * weight[v] * normal
        points[v, 2] = max(points[v, 2], floor)
    normals = vertex_normals()
    p_array.text = ' '.join(f'{x:.7g}' for x in points.ravel())

    # Ayakkabı köşelerine yeni normaller ver; diğer yüzeylerin normalleri değişmez.
    old = len(n_array.text.split()) // 3
    n_array.text = n_array.text.rstrip() + ' ' + ' '.join(f'{x:.6g}' for v in used for x in normals[v])
    n_array.set('count', str(3 * (old + len(used))))
    n_source.find(f'{n}technique_common/{n}accessor').set('count', str(old + len(used)))
    new_index = {v: old + i for i, v in enumerate(used)}
    for face in shoes:
        for corner in face:
            corner[n_at] = new_index[int(corner[v_at])]

    def fill(element, faces):
        element.set('count', str(len(faces)))
        element.find(n + 'vcount').text = ' '.join(str(len(f)) for f in faces)
        element.find(n + 'p').text = ' '.join(str(i) for f in faces for i in f.ravel())

    shoe = copy.deepcopy(skin)
    shoe.set('material', 'shoe')
    fill(skin, body)
    fill(shoe, shoes)
    mesh.insert(list(mesh).index(skin) + 1, shoe)

    effects, materials = root.find(n + 'library_effects'), root.find(n + 'library_materials')
    effect = copy.deepcopy(next(e for e in effects if e.get('id') == 'skin-mat-effect'))
    effect.set('id', 'shoe-effect')
    effects.append(effect)
    material = copy.deepcopy(next(e for e in materials if e.get('id') == 'skin-mat-material'))
    material.set('id', 'shoe-material')
    material.set('name', 'shoe-material')
    material.find(n + 'instance_effect').set('url', '#shoe-effect')
    materials.append(material)
    bound = 0
    for parent in list(root.iter(n + 'technique_common')):
        for item in parent.findall(n + 'instance_material'):
            if item.get('symbol') == 'skin-mat':
                binding = copy.deepcopy(item)
                binding.set('symbol', 'shoe')
                binding.set('target', '#shoe-material')
                parent.append(binding)
                bound += 1
    if not bound:
        raise SystemExit('Ten malzemesinin bağlandığı yer bulunamadı')
    return '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(root, encoding='unicode')


def texture_name(title):
    return title.lower().replace(' ', '_')


def write_life_model():
    write_text(LIFE / 'model.config',
               '<?xml version="1.0"?>\n<model><name>Hospital life</name><version>1.0</version>'
               '<sdf version="1.6">model.sdf</sdf><description>Recoloured Walking actor skins (CC0) '
               'and original signs; generated by tools/make_people_world.py</description></model>\n')
    write_text(LIFE / 'model.sdf', '<sdf version="1.6"><model name="hospital_life">'
               '<static>true</static><link name="empty"/></model></sdf>\n')
    source = add_shoes(WALK.read_text(encoding='utf-8'))
    for look, (top, bottom, skin, shoe) in LOOKS.items():
        dae = recolor(source, 'sweater-green-effect', top)
        dae = recolor(dae, 'jeans-blue-effect', bottom)
        dae = recolor(dae, 'shoe-effect', shoe)
        write_text(LIFE / 'meshes' / f'{look}.dae', recolor(dae, 'skin-mat-effect', skin))
    textures = LIFE / 'materials' / 'textures'
    textures.mkdir(parents=True, exist_ok=True)
    script = ''
    for title, subtitle in dict.fromkeys((s[1], s[2]) for s in SIGNS):
        image = Image.new('RGB', (1300, 300), (6, 92, 108))
        draw = ImageDraw.Draw(image)
        draw.rectangle((0, 0, 1299, 299), outline=(120, 210, 210), width=8)
        draw.text((55, 45), title, font=ImageFont.truetype(FONT, 110), fill='white')
        draw.text((60, 205), subtitle, font=ImageFont.truetype(FONT, 48), fill=(150, 225, 225))
        image.save(textures / f'{texture_name(title)}.png')
        script += (f'material HospitalLife/{texture_name(title)}\n{{\n technique {{ pass {{ lighting off\n'
                   f' texture_unit {{ texture {texture_name(title)}.png }}\n }} }}\n}}\n\n')
    write_text(LIFE / 'materials' / 'scripts' / 'life.material', script)


def actors(rows):
    return ''.join(ACTOR.format(
        name=name, look=look, speed=speed, trigger=trigger, x=route[0][0], y=route[0][1],
        points='\n'.join(f'          <point>{x} {y}</point>' for x, y in route))
        for name, look, speed, trigger, route in rows)


def decoration():
    return (''.join(PROP.format(name=n, model=m, x=x, y=y, yaw=a) for n, m, x, y, a in PROPS) +
            ''.join(SIGN.format(name=n, texture=texture_name(t), x=x, y=y, z=z, yaw=a)
                    for n, t, _, x, y, z, a in SIGNS))


def insert_before(text, marker, new):
    if text.count(marker) != 1:
        raise SystemExit(f'Beklenen satır bulunamadı veya birden fazla: {marker}')
    return text.replace(marker, new + marker)


def story_route():
    """Hikâye rotası: (x, y, yön) noktaları."""
    def shift(x0, x1, y0, y1, n=24):
        rows = []
        for i in range(n + 1):
            u = i / n
            y = y0 + (y1 - y0) * (1 - math.cos(math.pi * u)) / 2
            slope = (y1 - y0) * math.pi * math.sin(math.pi * u) / 2 / (x1 - x0)
            rows.append((x0 + (x1 - x0) * u, y, math.atan(slope)))
        return rows
    points = [(4.0, 0.0, 0.0)] + shift(*SHIFT_OUT, 0.0, SHIFT) + shift(*SHIFT_BACK, SHIFT, 0.0)
    for i in range(49):
        a = -HALF_PI + HALF_PI * i / 48
        points.append((21 + 3 * math.cos(a), 3 + 3 * math.sin(a), a + HALF_PI))
    return points + [(24.0, 20.0, HALF_PI)]


def route_position(points, target):
    """Verilen (x, y) noktasının rota üzerindeki uzaklığı; y=None ise yalnız x'e bakılır."""
    best, total = (float('inf'), 0.0), 0.0
    for a, b in zip(points, points[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        # Noktanın doğru parçası üzerindeki en yakın yeri (y=None ise aynı x'teki yeri)
        if target[1] is None:
            u = (target[0] - a[0]) / dx if abs(dx) > 1e-9 else 0.0
        else:
            u = ((target[0] - a[0]) * dx + (target[1] - a[1]) * dy) / max(length ** 2, 1e-12)
        u = min(1.0, max(0.0, u))
        x, y = a[0] + dx * u, a[1] + dy * u
        d = abs(x - target[0]) if target[1] is None else math.hypot(x - target[0], y - target[1])
        if d < best[0] - 1e-9:
            best = (d, total + length * u)
        total += length
    if best[0] > 0.05:
        raise SystemExit(f'{target} hikâye rotasının üzerinde değil')
    return best[1]


def story_text(text):
    """Ana sahnenin rotasını, başlangıç konumlarını ve kamera ayarını hikâyeye uyarlar."""
    points = story_route()
    rows = ''.join(f'          <point>{x:.6f} {y:.6f} {a:.8f}</point>\n' for x, y, a in points)
    text, count = re.subn(r'<route>.*?</route>', lambda _: '<route>\n' + rows + '        </route>',
                          text, count=1, flags=re.S)
    if count != 1:
        raise SystemExit('Ana sahnede rota bulunamadı')
    for old, new in (('<pose>8 0 1.075 ', '<pose>4 0 1.075 '),
                     ('<pose>5.0 0 0.02 0 0 0</pose>', '<pose>1.0 0 0.02 0 0 0</pose>'),
                     ('<speed>.6</speed>', f'<speed>{STORY_SPEED}</speed>\n'
                      f'        <head_turn>{STORY_HEAD_TURN}</head_turn>')):
        if text.count(old) != 1:
            raise SystemExit(f'Beklenen satır bulunamadı veya birden fazla: {old}')
        text = text.replace(old, new)
    rig = text.index('<model name="person_camera_rig">')
    fov = '<horizontal_fov>1.92</horizontal_fov>'
    if text.find(fov, rig) < 0 or text.count(ROBOT_URI) != 1:
        raise SystemExit('Kişi kamerası veya robot bulunamadı')
    at = text.find(fov, rig)
    text = (text[:at] + f'<horizontal_fov>{math.radians(STORY_CAMERA[0]):.6f}</horizontal_fov>' +
            text[at + len(fov):]).replace(ROBOT_URI, CARGO_URI)
    old = '<camera_pitch>0.5235987755982988</camera_pitch>'
    if text.count(old) != 1:
        raise SystemExit('Kamera eğimi bulunamadı')
    text = text.replace(old, f'<camera_pitch>{math.radians(STORY_CAMERA[1]):.10f}</camera_pitch>')
    pause = route_position(points, PAUSE_AT)
    text = insert_before(text, '        <camera_eye_offset>',
                         f'        <pauses>\n          <pause>{pause:.4f} {PAUSE_TIME}</pause>\n'
                         '        </pauses>\n        <third_person>2.5 1.6 2.5</third_person>\n')
    turn = route_position(points, (21.0, 0.0))
    glances = [(round(turn + g[1], 3), round(turn + g[2], 3)) if g[0] == 'turn' else
               tuple(round(route_position(points, p), 3) for p in g) for g in STORY_GLANCES]
    return text, glances


def use_person_skin(text):
    old = '<skin>\n        <filename>model://hospital_walking_actor/meshes/walk.dae</filename>'
    if text.count(old) != 1:
        raise SystemExit('Takip edilen kişinin modeli bulunamadı')
    return text.replace(old, '<skin>\n        <filename>model://hospital_life/meshes/person.dae</filename>')


def write_world(name, glances, people, always_back=False):
    text = (WORLDS / 'hospital_world.world').read_text(encoding='utf-8')
    # Takip edilen kişi de ayakkabılı modeli kullanır; yürüme animasyonu aynıdır.
    text = use_person_skin(text)
    if glances is STORY_GLANCES:
        text, glances = story_text(text)
    block = '        <glances>\n' + ''.join(
        f'          <glance>{a} {b}</glance>\n' for a, b in glances) + '        </glances>\n'
    if not always_back:      # <glances> yoksa kamera hep arkaya bakar
        text = insert_before(text, '        <camera_eye_offset>', block)
    text = insert_before(text, '    <model name="person_camera_rig">\n',
                         decoration() + actors(people) + (carried(people) if people is STORY_PEOPLE else '') + RIG)
    names = [e.get('name') or e.findtext('name') for e in ET.fromstring(text).find('world')
             if e.tag in ('model', 'actor', 'include')]
    if len(names) != len(set(names)):
        raise SystemExit('Aynı adı taşıyan modeller var')
    write_text(WORLDS / name, text)
    print(f'Yazıldı: {WORLDS / name}')


def write_cargo_robot():
    """Robot modelini kopyalayıp üstüne çanta ve kutu koyar (yalnız görüntü, çarpışma yok)."""
    text = (ROOT / 'models' / 'hospital_marble_hd2' / 'model.sdf').read_text(encoding='utf-8')
    text = insert_before(text, '      <gravity>false</gravity>\n', CARGO)
    folder = ROOT / 'models' / 'hospital_marble_hd2_cargo'
    write_text(folder / 'model.sdf', text)
    write_text(folder / 'model.config',
               '<?xml version="1.0"?>\n<model><name>MARBLE HD2 carrying a bag</name><version>1.0</version>'
               '<sdf version="1.6">model.sdf</sdf><description>hospital_marble_hd2 with a bag and a small box '
               '(visuals only); generated by tools/make_people_world.py</description></model>\n')
    return text


def write_lidar_robot(cargo):
    """Çantalı robota LiDAR ekler; 3B parçalar asıl modelden okunur."""
    top = LIDAR_Z - 0.035                      # LiDAR'ın alt yüzü
    text = insert_before(cargo, '      <gravity>false</gravity>\n',
                         LIDAR.format(x=LIDAR_X, z=LIDAR_Z, mount_z=(top + LIDAR_DECK) / 2,
                                      mount_len=round(top - LIDAR_DECK, 3)))
    folder = ROOT / 'models' / 'hospital_marble_hd2_lidar'
    write_text(folder / 'model.sdf', text)
    write_text(folder / 'model.config',
               '<?xml version="1.0"?>\n<model><name>MARBLE HD2 with LiDAR</name><version>1.0</version>'
               '<sdf version="1.6">model.sdf</sdf><description>hospital_marble_hd2 plus a 2-D LiDAR; '
               'generated by tools/make_people_world.py</description></model>\n')


def write_lidar_world():
    """Hikâye sahnesine LiDAR'lı robotu ve insanların LiDAR gövdelerini ekler."""
    text = (WORLDS / 'hospital_story.world').read_text(encoding='utf-8')
    if text.count(CARGO_URI) != 1:
        raise SystemExit('Çantalı robot modeli bulunamadı')
    text = text.replace(CARGO_URI, '<uri>model://hospital_marble_hd2_lidar</uri>')
    people = [('person', (4.0, 0.0))] + [(p[0], p[4][0]) for p in STORY_PEOPLE]
    text = insert_before(text, '    <model name="person_camera_rig">\n', ''.join(
        LIDAR_BODY.format(name=n, x=x, y=y, radius=PERSON_RADIUS) for n, (x, y) in people))
    ET.fromstring(text)
    write_text(WORLDS / 'hospital_lidar.world', text)
    print(f"Yazıldı: {WORLDS / 'hospital_lidar.world'}")


def main():
    write_life_model()
    write_world('hospital_cameras.world', GLANCES_CAMERAS, BACKGROUND)
    write_world('hospital_people.world', GLANCES_PEOPLE, BACKGROUND + CROSSING)
    write_world('hospital_story.world', STORY_GLANCES, STORY_PEOPLE)
    write_world('hospital_story_surekli.world', STORY_GLANCES, STORY_PEOPLE, always_back=True)
    write_lidar_robot(write_cargo_robot())
    write_lidar_world()


if __name__ == '__main__':
    main()
