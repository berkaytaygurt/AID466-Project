#!/usr/bin/env python3
"""
Hastane sahnesinde arka kameradan anket videosu kaydeder.

Simülasyon lockstep:=true ile açılmalıdır (kare kaybı olmaması için):
    ros2 launch following_study simulation.launch.py \\
        world:=hospital_world.world target_gap:=1.2 lockstep:=true
Kişi ikinci koridora girmeden ayrı terminalde:
    ros2 run following_study record_clip.py --gap 1.2
Dönüşü çekmek için kişi x=17 m'ye gelmeden:
    ros2 run following_study record_clip.py --gap 1.2 --segment turn
Yürüyen insanlar ve köşe dönüşü için world:=hospital_people.world ile:
    ros2 run following_study record_clip.py --gap 1.2 --segment scene [--camera third]

Dört olayın birleştiği anket videosu (45 s) için world:=hospital_story.world v_max:=2.0 ile:
    ros2 run following_study record_clip.py --gap 1.2 --segment story [--camera third]

- Kayıt, kişi seçilen bölümün başlangıç noktasına gelince başlar (SEGMENTS).
  Bütün videolarda aynı nokta kullanıldığı için kişinin yolu ve arka plan aynıdır.
- Hedef mesafe ve takip yöntemi (path/direct) kontrolcüden okunur. direct
  videolarının adında "_direct", geç yol verme videolarında "_late",
  son anda kenara çekilme videolarında "_avoidlate" bulunur.
- Kareler görüntünün simülasyon zaman damgasına göre seçilir; video gerçek hızda
  oynar ve tam DURATION saniyedir. Görüntünün üstüne yazı yazılmaz.
- Her karenin mesafesi odometriden hesaplanıp CSV'ye yazılır.
- Kontrollerden biri geçmezse dosya adı "_HATALI" ile biter ve çıkış kodu 1 olur.
"""

import argparse
import csv
import math
import os
import subprocess
import sys
import time
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image

DURATION = 20.0      # s (simülasyon zamanı); bölüm kendi süresini belirleyebilir
FPS = 25             # kameranın update_rate değeriyle aynı (hospital_world.world)
ROUTE_END = 13.0 + 1.5 * math.pi + 17.0   # m, rota uzunluğu (hospital_world.world)
# axis: başlangıçta ilerlenen eksen (0=x, 1=y), start: kaydın başladığı kişi konumu,
# line: diğer eksendeki orta çizgi, yaw: yön, left: rotanın kalan uzunluğu
SEGMENTS = {
    'straight': {'axis': 1, 'start': 6.3, 'line': 24.0, 'yaw': math.pi / 2, 'left': 20.0 - 6.3},
    'turn': {'axis': 0, 'start': 17.0, 'line': 0.0, 'yaw': 0.0, 'left': ROUTE_END - (17.0 - 8.0)},
    # Robot yol verirken mesafe bilerek değişir; RMSE sınırı uygulanmaz (steady=False).
    'scene': {'axis': 0, 'start': 14.5, 'line': 0.0, 'yaw': 0.0,
              'left': ROUTE_END - (14.5 - 8.0), 'steady': False},
    # hospital_story.world: kişi bir kez durur, robot bir kez yol verir. Robotun sapması
    # kişinin gerçek izine göre ölçülür.
    'story': {'axis': 0, 'start': 6.9, 'line': 0.0, 'yaw': 0.0,
              'left': 14.7 + 1.5 * math.pi + 17.0, 'steady': False,
              'duration': 45.0, 'pauses': True, 'v_max': 2.0},
}
ROBOT_FRONT = 0.70   # hospital_follower.py ile aynı
PERSON_RADIUS = 0.225
MAX_START_ERROR = 0.05   # m, kayıt başlarken izin verilen mesafe hatası
MAX_RMSE = 0.10          # m, proposal hedefi
MAX_ODOM_GAP = 0.2       # s, ölçüm için izin verilen en uzun odometri boşluğu
CAMERAS = {'rear': '/person/rear_cam/image_raw',       # kişinin gözünden
           'third': '/third_person/cam/image_raw'}     # dışarıdan (hospital_people.world)
OUTPUT_DIR = os.path.expanduser('~/ros2_ws/results/videos')
PIX_FMT = {'rgb8': 'rgb24', 'bgr8': 'bgr24'}


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def route_error(x, y):
    """Rotanın orta çizgisine uzaklık (verify_hospital_tracking.py ile aynı)."""
    first = math.hypot(x - max(0, min(21, x)), y)
    second = math.hypot(x - 24, y - max(3, min(20, y)))
    a = max(-math.pi / 2, min(0, math.atan2(y - 3, x - 21)))
    return min(first, second, math.hypot(x - 21 - 3 * math.cos(a), y - 3 - 3 * math.sin(a)))


def controller_settings(node, timeout):
    """Çalışan kontrolcünün (target_gap, follow_mode, yield_style, v_max, avoid_style)
    değerleri; okunamazsa None."""
    client = node.create_client(GetParameters, '/follower_node/get_parameters')
    if not client.wait_for_service(timeout_sec=timeout):
        return None
    future = client.call_async(GetParameters.Request(
        names=['target_gap', 'follow_mode', 'yield_style', 'v_max', 'avoid_style']))
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done() or len(future.result().values) != 5:
        return None
    gap, mode, style, v_max, avoid = future.result().values
    return (gap.double_value, mode.string_value, style.string_value, v_max.double_value,
            avoid.string_value)


class ClipRecorder(Node):

    def __init__(self, gap, segment, camera):
        super().__init__('video_recorder')
        self.gap = gap
        self.seg = SEGMENTS[segment]
        self.duration = self.seg.get('duration', DURATION)
        self.base = self.tmp = None        # set_output ile ayarlanır
        self.n_frames = int(round(self.duration * FPS))
        self.person, self.robot = [], []   # (t, x, y, yaw, v)
        self.pending = deque(maxlen=60)    # odometrisi beklenen görüntüler
        self.frames = []                   # (slot zamanı, görüntü damgası, tekrar mı)
        self.t0 = None
        self.prev = None
        self.proc = None
        self.error = None
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Odometry, '/person/odom',
                                 lambda m: self._odom(m, self.person), qos)
        self.create_subscription(Odometry, '/robot/odom',
                                 lambda m: self._odom(m, self.robot), qos)
        self.create_subscription(Image, CAMERAS[camera], self._image, qos)

    def set_output(self, base):
        self.base = base
        self.tmp = base + '.kayit.mp4'
        self.get_logger().info(
            f'{os.path.basename(base)}: kişinin {"xy"[self.seg["axis"]]}='
            f'{self.seg["start"]} m noktası bekleniyor.')

    def _odom(self, msg, rows):
        p = msg.pose.pose
        rows.append((stamp(msg), p.position.x, p.position.y, yaw(p.orientation),
                     msg.twist.twist.linear.x))
        if self.pending:
            self._process()

    @staticmethod
    def _at(rows, t):
        """Odometrinin t anındaki (x, y, yaw, v) değerleri."""
        a = np.array(rows[-300:])
        return [float(np.interp(t, a[:, 0], a[:, k])) for k in range(1, 5)]

    @property
    def filled(self):
        return len(self.frames) >= self.n_frames

    @property
    def done(self):
        if self.error:
            return True
        if not self.filled:
            return False
        # Son karenin konumunu hesaplayabilmek için odometri onu geçmeli.
        last = self.frames[-1][1]
        return self.person[-1][0] >= last and self.robot[-1][0] >= last

    def _try_start(self, s):
        px, py, pyaw, pv = self._at(self.person, s)
        rx, ry, ryaw, _ = self._at(self.robot, s)
        seg = self.seg
        along = (px, py)[seg['axis']]
        robot_side = (rx, ry)[1 - seg['axis']] - seg['line']
        if along < seg['start']:
            return False
        publishers = self.count_publishers('/cmd_vel')
        if publishers != 1:
            self.error = (f'/cmd_vel konusuna {publishers} düğüm yayın yapıyor, 1 olmalı; '
                          'eski kontrolcü açık kalmış olabilir')
        elif along > seg['start'] + 0.15:
            self.error = 'kişi başlangıç noktasını geçmiş, simülasyonu yeniden başlatın'
        elif pv < 0.05:
            self.error = 'kişi yürümüyor'
        elif pv * self.duration > seg['left'] - 0.1:
            self.error = f'rota {self.duration:.0f} s x {pv:.2f} m/s için kısa'
        elif (abs(robot_side) > 0.05 or abs(ryaw - seg['yaw']) > 0.05 or
              abs(pyaw - seg['yaw']) > 0.02):
            self.error = (f'robot düz yolda hizalı değil (kişi {px:.2f}, {py:.2f}; '
                          f'robot {rx:.3f}, {ry:.3f}; yön sapması robot '
                          f'{ryaw - seg["yaw"]:+.3f} kişi {pyaw - seg["yaw"]:+.3f} rad)')
        else:
            err = math.hypot(px - rx, py - ry) - ROBOT_FRONT - PERSON_RADIUS - self.gap
            if abs(err) > MAX_START_ERROR:
                self.error = (f'gerçek mesafe hedeften {err:+.3f} m farklı; '
                              f'kontrolcünün target_gap değeri {self.gap:.1f} mi?')
        if self.error:
            return False
        self.t0 = s
        return True

    def _image(self, msg):
        if not self.error and not self.filled:
            self.pending.append(msg)
            self._process()

    def _process(self):
        while self.pending and not self.error and not self.filled:
            s = stamp(self.pending[0])
            if self.t0 is None:
                # Başlangıç kararı için iki odometri de bu görüntünün anına ulaşmalı.
                if (not self.person or not self.robot or
                        min(self.person[-1][0], self.robot[-1][0]) < s):
                    return
                if not self._try_start(s):
                    self.pending.popleft()
                    continue
            self._write(self.pending.popleft(), s)

    def _write(self, msg, s):
        if self.proc is None:
            if msg.encoding not in PIX_FMT:
                self.error = f'desteklenmeyen görüntü biçimi: {msg.encoding}'
                return
            self.proc = subprocess.Popen(
                ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo',
                 '-pix_fmt', PIX_FMT[msg.encoding], '-s', f'{msg.width}x{msg.height}',
                 '-r', str(FPS), '-i', 'pipe:0', '-an', '-c:v', 'libx264',
                 '-pix_fmt', 'yuv420p', '-preset', 'medium', '-crf', '18', self.tmp],
                stdin=subprocess.PIPE)
            self.get_logger().info('Kayıt başladı.')
        half = 0.5 / FPS
        while not self.filled:
            slot = self.t0 + len(self.frames) / FPS
            if slot > s + half:
                break
            repeat = slot < s - half and self.prev is not None
            source = self.prev if repeat else msg
            self.proc.stdin.write(bytes(source.data))
            self.frames.append((slot, stamp(source), repeat))
        self.prev = msg

    def finish(self):
        """Videoyu kapatır, ölçümleri yazar ve sorunların listesini döndürür."""
        problems = [self.error] if self.error else []
        if self.proc:
            self.proc.stdin.close()
            if self.proc.wait(timeout=120) != 0:
                problems.append('ffmpeg hata verdi')
        if not self.filled:
            if not self.error:
                problems.append(f'{len(self.frames)}/{self.n_frames} kare alınabildi')
            return problems

        t = np.array([f[1] for f in self.frames])
        p, r = np.array(self.person), np.array(self.robot)
        if p[-1, 0] < t[-1] or r[-1, 0] < t[-1]:
            problems.append('odometri son kareden önce kesildi')
        for name, rows in (('kişi', p), ('robot', r)):
            times = rows[(rows[:, 0] >= t[0] - 0.2) & (rows[:, 0] <= t[-1] + 0.2), 0]
            if len(times) < 2 or np.diff(times).max() > MAX_ODOM_GAP:
                problems.append(f'{name} odometrisinde {MAX_ODOM_GAP} s üstü boşluk var')
        px, py, pv = (np.interp(t, p[:, 0], p[:, k]) for k in (1, 2, 4))
        rx, ry = (np.interp(t, r[:, 0], r[:, k]) for k in (1, 2))
        gap = np.hypot(px - rx, py - ry) - ROBOT_FRONT - PERSON_RADIUS
        rmse = float(np.sqrt(np.mean((gap - self.gap) ** 2)))
        repeats = sum(f[2] for f in self.frames)
        robot_v = np.hypot(np.diff(rx), np.diff(ry)) / np.maximum(np.diff(t), 1e-6)
        if self.seg.get('pauses'):
            # Robot, kişinin başladığı noktanın gerisinden geldiği için başlangıçtaki
            # düz yolu da ize ekle.
            back = np.arange(5.0, 0.0, -0.02)[:, None]
            heading = np.array([[math.cos(p[0, 3]), math.sin(p[0, 3])]])
            trail = np.vstack([p[0, 1:3] - back * heading, p[:, 1:3]])
            side = max(float(np.hypot(trail[:, 0] - x, trail[:, 1] - y).min())
                       for x, y in zip(rx, ry))
        else:
            side = max(route_error(x, y) for x, y in zip(rx, ry))
        if repeats:
            problems.append(f'{repeats} kare eksik (simülasyonu lockstep:=true ile açın)')
        if self.seg.get('steady', True) and rmse > MAX_RMSE:
            problems.append(f'mesafe RMSE {rmse:.3f} m > {MAX_RMSE} m')
        if not self.seg.get('pauses') and pv.min() < 0.5 * np.median(pv):
            problems.append('kişi kayıt sırasında durdu')

        with open(self.base + '_frames.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['frame', 't_video', 'image_stamp', 'repeated', 'gap',
                        'person_x', 'person_y', 'person_speed', 'robot_x', 'robot_y'])
            for i, (slot, s, rep) in enumerate(self.frames):
                w.writerow([i, f'{slot - self.t0:.3f}', f'{s:.3f}', int(rep), f'{gap[i]:.4f}',
                            f'{px[i]:.4f}', f'{py[i]:.4f}', f'{pv[i]:.3f}',
                            f'{rx[i]:.4f}', f'{ry[i]:.4f}'])
        self.get_logger().info(
            f'{self.n_frames} kare, {repeats} tekrar | mesafe ort {gap.mean():.3f}, '
            f'RMSE {rmse:.4f}, min {gap.min():.3f}, maks {gap.max():.3f} m | '
            f'kişi ({px[0]:.2f}, {py[0]:.2f})->({px[-1]:.2f}, {py[-1]:.2f}), '
            f'hız {pv.mean():.2f} m/s | '
            f'robot hızı {robot_v.mean():.3f} ± {robot_v.std():.3f} m/s, '
            f'yoldan sapma en fazla {side:.3f} m | hedefin ±10 cm içinde geçen süre '
            f'%{100 * np.mean(np.abs(gap - self.gap) <= 0.10):.0f}')
        return problems


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--gap', type=float, default=1.2,
                        help='Kontrolcüde ayarlı hedef mesafe (m); kayıtta kontrol edilir')
    parser.add_argument('--segment', choices=list(SEGMENTS), default='straight',
                        help='straight: ikinci düz koridor, turn: köşe dönüşü, '
                             'scene: yayalar ve köşe dönüşü (hospital_people.world), '
                             'story: dört olay, 45 s (hospital_story.world)')
    parser.add_argument('--camera', choices=list(CAMERAS), default='rear',
                        help='rear: kişinin gözünden, third: dışarıdan')
    parser.add_argument('--timeout', type=float, default=600.0, help='En uzun bekleme (s)')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    os.makedirs(OUTPUT_DIR, exist_ok=True)
    rclpy.init(args=sys.argv)
    node = ClipRecorder(args.gap, args.segment, args.camera)
    deadline = time.monotonic() + args.timeout
    settings = controller_settings(node, min(60.0, args.timeout))
    mode = settings[1] if settings else 'path'
    base = os.path.join(OUTPUT_DIR,
                        'clip_' + ('' if args.segment == 'straight' else args.segment + '_') +
                        f'gap_{args.gap:.1f}m' + ('_direct' if mode == 'direct' else '') +
                        ('_late' if args.segment in ('scene', 'story') and settings and
                         settings[2] == 'late' else '') +
                        ('_avoidlate' if settings and settings[4] == 'late' else '') +
                        ('_third' if args.camera == 'third' else ''))
    node.set_output(base)
    if settings is None:
        node.error = 'kontrolcünün ayarları okunamadı (simülasyon açık mı?)'
    elif abs(settings[0] - args.gap) > 1e-6:
        node.error = f'kontrolcünün hedefi {settings[0]:.2f} m, --gap {args.gap:.2f} m'
    elif abs(settings[3] - node.seg.get('v_max', settings[3])) > 1e-6:
        node.error = (f'robotun hız sınırı {settings[3]:.2f} m/s, bu bölüm için '
                      f'v_max:={node.seg["v_max"]} olmalı')
    try:
        while rclpy.ok() and not node.done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    problems = node.finish()
    final = base + ('_HATALI.mp4' if problems else '.mp4')
    if os.path.exists(node.tmp):
        os.replace(node.tmp, final)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    if problems:
        print('KAYIT GEÇERSİZ: ' + '; '.join(problems), flush=True)
        sys.exit(1)
    print(f'Kayıt tamam: {final}', flush=True)


if __name__ == '__main__':
    main()
