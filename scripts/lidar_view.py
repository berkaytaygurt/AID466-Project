#!/usr/bin/env python3
"""LiDAR görüntüsünü ve boş/dolu alan haritasını üretir.

world:=hospital_lidar.world ile açılan simülasyonda çalışır:
    ros2 run following_study lidar_view.py --window
    ros2 run following_study lidar_view.py --save ~/ros2_ws/results/lidar_harita

- Soldaki görüntü: LiDAR'ın o anki taraması. Robot ortadadır ve yukarı bakar. Önündeki
  şerit, LiDAR freninin baktığı alandır; fren çalışınca kırmızı olur.
- Sağdaki harita: koyu gri boş, beyaz dolu, siyah henüz görülmemiş alandır. Lazerin geçtiği
  hücreler boş, çarptığı hücreler dolu sayılır. Yürüyen insanların izi, lazer aynı yerden
  yeniden geçince silinir.
- Arka plan tam siyahtır; görüntü başka bir videonun üstüne konabilir.
- İnsanların konumu kullanılmaz; harita yalnız /scan ile çizilir. Robotun kendi konumu
  simülasyondan (/robot/odom) alınır. Yani bu bir SLAM değildir: robot haritayı
  çıkarırken kendi yerini tahmin etmez.

Yayınlar: /map (nav_msgs/OccupancyGrid), /lidar/view (sensor_msgs/Image, 1440x720)
--save, kapanırken harita.pgm + harita.yaml (ROS harita biçimi) ve gorunum.png yazar.
"""
import argparse
import array
import math
import os
import signal
import sys
from collections import deque

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from PIL import Image as PILImage, ImageDraw, ImageFont
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool

RES = 0.05                                  # m, harita hücresi
X0, Y0, X1, Y1 = -3.0, -9.0, 31.0, 23.0     # m, haritanın sınırları
HIT, MISS, LOW, HIGH = 0.9, -0.4, -4.0, 4.0   # log-odds artışları ve sınırları
OCCUPIED, FREE = 0.6, -0.6                  # dolu / boş sayma eşikleri
LIDAR_X = 0.30                              # LiDAR'ın robot merkezine uzaklığı (m)
ROBOT_FRONT, ROBOT_REAR, ROBOT_HALF = 0.70, 0.52, 0.335
MAP_VIEW = (-2.0, -9.0, 32.0)               # m, haritada gösterilen x0, y0 ve kenar
LANE_HALF, LANE_LENGTH = 0.40, 1.5          # fren şeridi (hospital_follower.py ile aynı en)
PANEL, VIEW = 720, 6.0                      # piksel; LiDAR görüntüsünün yarıçapı (m)
TEXT = {
    'tr': dict(scan='LiDAR taraması', near='Önde en yakın nokta', none='engel yok', rings='Halkalar 1 m aralıklı, robot yukarı bakıyor',
               brake='FREN', map="LiDAR'dan çıkarılan harita", key1='Koyu gri: boş   Beyaz: dolu   Siyah: görülmedi',
               key2='Turuncu: o anki tarama   Mavi: robotun yolu', comma=True),
    'en': dict(scan='LiDAR scan', near='Nearest point ahead', none='none', rings='Rings every 1 m, robot faces up',
               brake='BRAKE', map='Map built from the LiDAR', key1='Dark grey: free   White: occupied   Black: not seen',
               key2='Orange: current scan   Blue: robot path', comma=False),
}
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GridMap:
    """Konumu bilinen taramalardan log-odds doluluk haritası."""

    def __init__(self):
        self.w, self.h = round((X1 - X0) / RES), round((Y1 - Y0) / RES)
        self.log = np.zeros((self.h, self.w), np.float32)

    def cell(self, x, y):
        return (np.floor((np.asarray(x) - X0) / RES).astype(int),
                np.floor((np.asarray(y) - Y0) / RES).astype(int))

    def add(self, lx, ly, ends_x, ends_y, hits):
        free = np.zeros((self.h, self.w), np.uint8)
        start = tuple(int(v) for v in self.cell(lx, ly))
        cx, cy = self.cell(ends_x, ends_y)
        for x, y in zip(cx, cy):
            cv2.line(free, start, (int(x), int(y)), 1)
        ok = hits & (cx >= 0) & (cx < self.w) & (cy >= 0) & (cy < self.h)
        hit = np.zeros_like(free)
        hit[cy[ok], cx[ok]] = 1
        self.log[(free == 1) & (hit == 0)] += MISS
        self.log[hit == 1] += HIT
        np.clip(self.log, LOW, HIGH, out=self.log)

    def occupancy(self):
        grid = np.full((self.h, self.w), -1, np.int8)
        grid[self.log <= FREE] = 0
        grid[self.log >= OCCUPIED] = 100
        return grid


class LidarView(Node):

    def __init__(self, window, save, lang='tr'):
        self.t = TEXT[lang]
        super().__init__('lidar_view')
        self.window, self.save = window, save
        self.grid = GridMap()
        self.odom = deque(maxlen=200)      # (t, x, y, yaw)
        self.scans = deque(maxlen=20)      # odometrisi beklenen taramalar
        self.track = []
        self.braking = False
        self.last_map = -1.0
        self.frame = None
        self.fonts = (ImageFont.truetype(BOLD, 34), ImageFont.truetype(FONT, 28),
                      ImageFont.truetype(FONT, 24))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.view_pub = self.create_publisher(Image, '/lidar/view', 10)
        self.create_subscription(Odometry, '/robot/odom', self.on_odom, 50)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, '/follower/lidar_braking',
                                 lambda m: setattr(self, 'braking', m.data), 10)
        self.get_logger().info('LiDAR taraması (/scan) bekleniyor.')

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom.append((stamp(msg), p.position.x, p.position.y, yaw(p.orientation)))
        self.process()

    def on_scan(self, msg):
        self.scans.append(msg)
        self.process()

    def process(self):
        while self.scans and self.odom and self.odom[-1][0] >= stamp(self.scans[0]):
            scan = self.scans.popleft()
            t = stamp(scan)
            if t < self.odom[0][0]:
                continue
            a = np.array(self.odom)
            x, y = (float(np.interp(t, a[:, 0], a[:, k])) for k in (1, 2))
            h = float(np.interp(t, a[:, 0], np.unwrap(a[:, 3])))
            self.update(scan, t, x, y, h)

    def update(self, scan, t, x, y, h):
        ranges = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + scan.angle_increment * np.arange(len(ranges))
        hits = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges < scan.range_max)
        # Sonsuz ölçüm, menzil içinde engel yok demektir. Diğer geçersiz ölçümler atılır.
        keep = hits | np.isposinf(ranges)
        ranges = np.where(hits, ranges, scan.range_max)[keep]
        angles, hits = angles[keep], hits[keep]
        lx, ly = x + LIDAR_X * math.cos(h), y + LIDAR_X * math.sin(h)
        ends_x, ends_y = lx + ranges * np.cos(angles + h), ly + ranges * np.sin(angles + h)
        self.grid.add(lx, ly, ends_x, ends_y, hits)
        if not self.track or math.hypot(x - self.track[-1][0], y - self.track[-1][1]) > 0.1:
            self.track.append((x, y))
        # Görüntüde robotun merkezi ortadadır: ileri yukarı, sol sola.
        forward = LIDAR_X + ranges * np.cos(angles)
        left = ranges * np.sin(angles)
        self.frame = np.hstack([self.draw_radar(forward, left, hits),
                                self.draw_map(x, y, h, ends_x[hits], ends_y[hits])])
        msg = Image(height=PANEL, width=2 * PANEL, encoding='bgr8', step=6 * PANEL)
        msg.header.stamp = scan.header.stamp
        msg.header.frame_id = 'lidar'
        msg.data = array.array('B', self.frame.tobytes())   # bytes ataması çok yavaştır
        self.view_pub.publish(msg)
        if t - self.last_map >= 1.0 or t < self.last_map:
            self.last_map = t
            self.publish_map(scan.header.stamp)
        if self.window:
            cv2.imshow('LiDAR ve harita', self.frame)
            cv2.waitKey(1)

    def publish_map(self, time_stamp):
        msg = OccupancyGrid()
        msg.header.stamp, msg.header.frame_id = time_stamp, 'world'
        msg.info.resolution = RES
        msg.info.width, msg.info.height = self.grid.w, self.grid.h
        msg.info.origin.position.x, msg.info.origin.position.y = X0, Y0
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array('b', self.grid.occupancy().tobytes())
        self.map_pub.publish(msg)

    def text(self, image, rows):
        """Türkçe harfler için yazıları PIL ile çizer: (x, y, yazı, font, RGB renk)."""
        picture = PILImage.fromarray(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(picture)
        for tx, ty, value, font, color in rows:
            draw.text((tx, ty), value, font=self.fonts[font], fill=color)
        return cv2.cvtColor(np.array(picture), cv2.COLOR_RGB2BGR)

    def draw_radar(self, forward, left, hits):
        c, s = PANEL // 2, PANEL / 2 / VIEW
        image = np.zeros((PANEL, PANEL, 3), np.uint8)

        def px(f, l):
            return np.stack([c - np.asarray(l) * s, c - np.asarray(f) * s], -1).round().astype(np.int32)

        cv2.fillPoly(image, [px(forward, left)], (44, 52, 12))
        for r in range(1, int(VIEW) + 1):
            cv2.circle(image, (c, c), int(r * s), (100, 110, 40), 1, cv2.LINE_AA)
        cv2.line(image, (c, 0), (c, PANEL), (80, 88, 32), 1)
        cv2.line(image, (0, c), (PANEL, c), (80, 88, 32), 1)
        lane = px([ROBOT_FRONT, ROBOT_FRONT, ROBOT_FRONT + LANE_LENGTH, ROBOT_FRONT + LANE_LENGTH],
                  [LANE_HALF, -LANE_HALF, -LANE_HALF, LANE_HALF])
        color = (60, 60, 235) if self.braking else (60, 170, 240)
        tint = image.copy()
        cv2.fillPoly(tint, [lane], color)
        weight = 0.6 if self.braking else 0.2
        image = cv2.addWeighted(tint, weight, image, 1 - weight, 0)
        cv2.polylines(image, [lane], True, color, 2, cv2.LINE_AA)
        body = px([ROBOT_FRONT, ROBOT_FRONT, -ROBOT_REAR, -ROBOT_REAR],
                  [ROBOT_HALF, -ROBOT_HALF, -ROBOT_HALF, ROBOT_HALF])
        cv2.fillPoly(image, [body], (200, 200, 200), cv2.LINE_AA)
        cv2.circle(image, tuple(int(v) for v in px(LIDAR_X, 0.0)), 6, (30, 30, 30), -1, cv2.LINE_AA)
        for p in px(forward[hits], left[hits]):
            cv2.circle(image, (int(p[0]), int(p[1])), 3, (120, 255, 140), -1, cv2.LINE_AA)
        # Yazıların altı siyah kalsın ki tarama yazıların üstüne gelmesin.
        image[:84], image[-40:] = 0, 0
        # Fren şeridindeki en yakın nokta; hospital_follower.py ile aynı hesap, aynı tarama.
        lane_hit = hits & (forward > LIDAR_X) & (np.abs(left) <= LANE_HALF)
        near = f'{max(0.0, forward[lane_hit].min() - ROBOT_FRONT):.2f} m' if lane_hit.any() else self.t['none']
        if self.t['comma']:
            near = near.replace('.', ',')
        rows = [(14, 4, self.t['scan'], 0, (240, 250, 250)),
                (14, 46, f"{self.t['near']}: {near}", 1, (200, 225, 225)),
                (14, PANEL - 34, self.t['rings'], 2, (170, 195, 195))]
        if self.braking:
            rows.append((PANEL - 150, 4, self.t['brake'], 0, (255, 100, 100)))
        rows += [(c + 5, c - int(r * s) + 2, f'{r} m', 2, (160, 190, 190)) for r in (2, 4)]
        return self.text(image, rows)

    def draw_map(self, x, y, h, hit_x, hit_y):
        grid = self.grid.occupancy()
        picture = np.zeros(grid.shape + (3,), np.uint8)
        picture[grid == 0] = (92, 80, 70)
        # Duvarlar küçük görüntüde de seçilsin diye dolu hücreler bir hücre kalın çizilir.
        picture[cv2.dilate((grid == 100).astype(np.uint8), np.ones((2, 2), np.uint8)) == 1] = 255
        x0, y0, side = MAP_VIEW
        (a, c), n = self.grid.cell(x0, y0), int(round(side / RES))
        size = PANEL - 124                  # üstte başlık, altta iki satır açıklama
        ox, oy, k = (PANEL - size) // 2, 48, size / side
        image = np.zeros((PANEL, PANEL, 3), np.uint8)
        image[oy:oy + size, ox:ox + size] = cv2.resize(
            picture[c:c + n, a:a + n][::-1], (size, size), interpolation=cv2.INTER_AREA)

        def px(mx, my):
            return np.stack([ox + (np.asarray(mx) - x0) * k,
                             oy + size - (np.asarray(my) - y0) * k], -1).round().astype(np.int32)

        for p in px(hit_x, hit_y):
            cv2.circle(image, (int(p[0]), int(p[1])), 2, (40, 150, 255), -1)
        if len(self.track) > 1:
            t = np.array(self.track)
            cv2.polylines(image, [px(t[:, 0], t[:, 1])], False, (255, 170, 70), 3, cv2.LINE_AA)
        f = np.array([1.0, -0.7, -0.7])
        l = np.array([0.0, 0.6, -0.6])
        arrow = px(x + f * math.cos(h) - l * math.sin(h), y + f * math.sin(h) + l * math.cos(h))
        cv2.fillPoly(image, [arrow], (120, 255, 140), cv2.LINE_AA)
        image[:oy], image[oy + size:] = 0, 0
        image[:, :ox], image[:, ox + size:] = 0, 0
        return self.text(image, [
            (14, 4, self.t['map'], 0, (240, 250, 250)),
            (14, PANEL - 70, self.t['key1'], 2, (200, 215, 215)),
            (14, PANEL - 36, self.t['key2'], 2, (200, 215, 215))])

    def finish(self):
        if not self.save or self.frame is None:
            return
        os.makedirs(self.save, exist_ok=True)
        grid = self.grid.occupancy()
        picture = np.full(grid.shape, 205, np.uint8)     # map_server: 205 = bilinmiyor
        picture[grid == 0] = 254
        picture[grid == 100] = 0
        cv2.imwrite(os.path.join(self.save, 'harita.pgm'), picture[::-1])
        with open(os.path.join(self.save, 'harita.yaml'), 'w') as f:
            f.write(f'image: harita.pgm\nresolution: {RES}\norigin: [{X0}, {Y0}, 0.0]\n'
                    'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
        cv2.imwrite(os.path.join(self.save, 'gorunum.png'), self.frame)
        print(f'Harita kaydedildi: {self.save}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--window', action='store_true', help='Görüntüyü pencerede göster')
    parser.add_argument('--save', metavar='KLASÖR', help='Kapanırken haritayı bu klasöre yaz')
    parser.add_argument('--lang', choices=list(TEXT), default='tr', help='Görüntüdeki yazıların dili')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)   # kapanırken harita kaydedilsin
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = LidarView(args.window, os.path.expanduser(args.save) if args.save else None, args.lang)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        if args.window:
            cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
