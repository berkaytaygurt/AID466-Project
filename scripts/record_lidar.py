#!/usr/bin/env python3
"""LiDAR görüntüsünü ve haritayı ana videodan ayrı bir videoya kaydeder.

Video ana videolarla aynı boyutta (1280x720), 25 fps ve 45 saniyedir; kişi aynı noktaya
(x=6,9 m) gelince başlar. Arka plan siyahtır: sol üstte LiDAR, sol altta harita (ikisi de
360x360) vardır. İstenirse kırpılır veya ana videonun üstüne konur.

Ana videolarda LiDAR freni olmadığı için burada da kapalı kalmalıdır (varsayılan):
    ros2 launch following_study simulation.launch.py world:=hospital_lidar.world \\
        target_gap:=1.2 v_max:=2.0 lockstep:=true
    ros2 run following_study lidar_view.py
    ros2 run following_study record_lidar.py --output radar_harita.mp4

LiDAR 10 Hz olduğu için görüntü saniyede 10 kez değişir. Her kare, o andan önceki en yeni
görüntüdür. Videonun yanına yazılan CSV'de kişinin ve robotun konumları vardır; ana
videonun CSV'siyle karşılaştırılabilir.
"""
import argparse
import csv
import os
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image

FPS, START_X = 25, 6.9                  # record_clip.py 'story' bölümüyle aynı
WIDTH, HEIGHT = 1280, 720
MAX_AGE = 0.25                          # s, bir karedeki LiDAR görüntüsünün en büyük yaşı


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Recorder(Node):

    def __init__(self, duration, output):
        super().__init__('lidar_recorder')
        self.total = int(round(duration * FPS))
        self.person, self.robot, self.views = [], [], []
        self.t0, self.error = None, None
        self.ages = []
        self.proc = subprocess.Popen(
            ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24',
             '-s', f'{WIDTH}x{HEIGHT}', '-r', str(FPS), '-i', 'pipe:0', '-an', '-c:v', 'libx264',
             '-pix_fmt', 'yuv420p', '-preset', 'medium', '-crf', '16', output],
            stdin=subprocess.PIPE)
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Odometry, '/person/odom', self.on_person, qos)
        self.create_subscription(Odometry, '/robot/odom', lambda m: self.add(self.robot, m), qos)
        self.create_subscription(Image, '/lidar/view', self.on_view, qos)

    @staticmethod
    def add(rows, msg):
        p = msg.pose.pose.position
        rows.append((stamp(msg), p.x, p.y))

    @property
    def done(self):
        if self.error or self.t0 is None:
            return bool(self.error)
        end = self.t0 + (self.total - 1) / FPS
        return (len(self.ages) >= self.total and self.robot[-1][0] >= end and
                self.person[-1][0] >= end)

    def on_person(self, msg):
        self.add(self.person, msg)
        if self.t0 is None and self.person[-1][1] >= START_X:
            if len(self.person) < 2 or self.person[-1][1] > START_X + 0.15:
                self.error = 'kişi başlangıç noktasını geçmiş, simülasyonu yeniden başlatın'
                return
            (ta, xa, _), (tb, xb, _) = self.person[-2:]
            self.t0 = ta + (tb - ta) * (START_X - xa) / max(xb - xa, 1e-9)

    def on_view(self, msg):
        self.views.append((stamp(msg), msg))
        while self.t0 is not None and len(self.ages) < self.total:
            t = self.t0 + len(self.ages) / FPS
            # t'den yeni bir görüntü geldiyse t anındaki en son görüntü elimizdedir.
            if self.views[-1][0] <= t:
                return
            while len(self.views) > 1 and self.views[1][0] <= t:
                self.views.pop(0)
            if self.views[0][0] > t:
                self.error = 'kayıt başlarken LiDAR görüntüsü yoktu (lidar_view.py açık mı?)'
                return
            self.write(self.views[0][1])
            self.ages.append(t - self.views[0][0])
        if self.t0 is None:
            del self.views[:-10]

    def write(self, msg):
        view = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        n, half = msg.height, HEIGHT // 2
        canvas = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
        for row, panel in enumerate((view[:, :n], view[:, n:])):
            canvas[row * half:(row + 1) * half, :half] = cv2.resize(
                panel, (half, half), interpolation=cv2.INTER_AREA)
        self.proc.stdin.write(canvas.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--duration', type=float, default=45.0, help='Süre (s)')
    parser.add_argument('--output', default='~/ros2_ws/results/videos/radar_harita.mp4')
    parser.add_argument('--timeout', type=float, default=400.0, help='En uzun bekleme (s)')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    output = os.path.abspath(os.path.expanduser(args.output))
    os.makedirs(os.path.dirname(output), exist_ok=True)
    rclpy.init(args=sys.argv)
    node = Recorder(args.duration, output)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and not node.done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.proc.stdin.close()
    problems = [node.error] if node.error else []
    if node.proc.wait(timeout=120) != 0:
        problems.append('ffmpeg hata verdi')
    if len(node.ages) < node.total:
        problems.append(f'{len(node.ages)}/{node.total} kare alınabildi')
    if node.ages and max(node.ages) > MAX_AGE:
        problems.append(f'LiDAR görüntüsü en fazla {max(node.ages):.2f} s eski kaldı')
    if node.ages and node.robot:
        t = node.t0 + np.arange(len(node.ages)) / FPS
        p, r = np.array(node.person), np.array(node.robot)
        columns = [np.interp(t, a[:, 0], a[:, k]) for a in (p, r) for k in (1, 2)]
        with open(os.path.splitext(output)[0] + '_frames.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_video', 'stamp', 'person_x', 'person_y', 'robot_x', 'robot_y', 'lidar_age'])
            for i, row in enumerate(zip(*columns)):
                w.writerow([f'{i / FPS:.3f}', f'{t[i]:.3f}', *(f'{v:.4f}' for v in row),
                            f'{node.ages[i]:.3f}'])
        print(f'{len(t)} kare, LiDAR görüntüsünün yaşı en fazla {max(node.ages):.2f} s', flush=True)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    if problems:
        print('KAYIT GEÇERSİZ: ' + '; '.join(problems), flush=True)
        sys.exit(1)
    print(f'Kayıt tamam: {output}', flush=True)


if __name__ == '__main__':
    main()
