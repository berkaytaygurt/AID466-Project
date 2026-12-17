#!/usr/bin/env python3
"""Build videolar/demo_v2.mp4 from the existing demo and survey clips (no simulation needed).

Changes compared with videolar/demo.mp4:
  1. The system diagram stays on screen 8 s instead of 4 s, so it can be read and explained.
  2. New 7 s segment: one survey clip full screen, exactly as participants see it
     (1_surekli_arkaya_bakan/1.2m.mp4, seconds 15-22: the doctor passes, the person
     steps aside, the robot follows the person's path).
  3. New 10 s segment after the diagram: screen recording of Gazebo with the camera
     following the robot, `ros2 node list` and `/follower/gap` streaming (videolar/ros_canli_v2.mp4).
  4. The round-2 card states the pre-registered rule for choosing the refined distance.
     After round 1, pass --round2-distance and --round2-clip to show the real clip.

Usage (from the repository root):
    python3 tools/make_demo_v2.py
    python3 tools/make_demo_v2.py --round2-distance 1.4 \
        --round2-clip videolar/1_surekli_arkaya_bakan/1.4m.mp4
Needs ffmpeg and Pillow. Output: 1920x1080, 25 fps, H.264, silent.
"""
import argparse
from pathlib import Path
import subprocess
import tempfile

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
BG, INK, GREY, ORANGE = (251, 251, 248), (20, 20, 20), (85, 85, 85), (232, 106, 51)
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
W, H, FPS = 1920, 1080, 25

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument('--demo', default=str(ROOT / 'videolar/demo.mp4'))
p.add_argument('--pov', default=str(ROOT / 'videolar/1_surekli_arkaya_bakan/1.2m.mp4'))
p.add_argument('--pov-start', type=float, default=15.0)
p.add_argument('--pov-length', type=float, default=7.0)
p.add_argument('--ros-clip', default=str(ROOT / 'videolar/ros_canli_v2.mp4'),
               help='screen recording of Gazebo + ROS 2 terminals (shown after the diagram); "" to skip')
p.add_argument('--ros-start', type=float, default=0.0)
p.add_argument('--ros-length', type=float, default=10.0)
p.add_argument('--ros-crop', default='1820:1048:70:27',
               help='ffmpeg crop w:h:x:y that removes the desktop top bar and dock')
p.add_argument('--round2-distance', type=float)
p.add_argument('--round2-clip', help='survey clip of the refined distance (shown 8 s after the card)')
p.add_argument('--round2-clip-start', type=float, default=15.0)
p.add_argument('--out', default=str(ROOT / 'videolar/demo_v2.mp4'))
a = p.parse_args()


def font(path, size):
    return ImageFont.truetype(path, size)


def centred(draw, y, text, f, fill):
    w = draw.textlength(text, font=f)
    draw.text(((W - w) / 2, y), text, font=f, fill=fill)


def header(path, text, sub):
    im = Image.new('RGB', (W, 60), BG)
    d = ImageDraw.Draw(im)
    d.text((20, 10), text, font=font(BOLD, 32), fill=INK)
    w = d.textlength(sub, font=font(FONT, 24))
    d.text((W - 20 - w, 18), sub, font=font(FONT, 24), fill=GREY)
    im.save(path)


def round2_card(path):
    im = Image.new('RGB', (W, H), BG)
    d = ImageDraw.Draw(im)
    title = 'Round 2: refined distance'
    if a.round2_distance:
        title += f' = {a.round2_distance:.1f} m'
    centred(d, 250, title, font(BOLD, 64), INK)
    body = font(FONT, 38)
    lines = ['Rule fixed before data collection:',
             'the distance that round-1 participants rate "about right" on average',
             '(3 on a scale from 1 = much too close to 5 = much too far),',
             'interpolated between 0.6, 1.2 and 2.0 m and rounded to 0.1 m.',
             '',
             'New participants compare it with the round-1 safest distance.']
    for i, line in enumerate(lines):
        centred(d, 400 + i * 62, line, body, GREY if i else INK)
    if not a.round2_distance:
        centred(d, 830, 'Clip added after round 1', font(BOLD, 36), ORANGE)
    im.save(path)


def label(path, text, sub):
    """Transparent overlay with a label box in the top-left corner."""
    im = Image.new('RGBA', (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    f1, f2 = font(BOLD, 40), font(FONT, 28)
    w = max(d.textlength(text, font=f1), d.textlength(sub, font=f2)) + 48
    d.rounded_rectangle((24, 24, 24 + w, 150), 10, fill=(251, 251, 248, 235))
    d.text((48, 40), text, font=f1, fill=INK)
    d.text((48, 98), sub, font=f2, fill=GREY)
    im.save(path)


with tempfile.TemporaryDirectory() as tmp:
    tmp = Path(tmp)
    round2_card(tmp / 'round2.png')
    label(tmp / 'pov.png', "What a participant watches",
          'survey clip as shown, 1.2 m, always looking back (no text in the real clip)')
    inputs = ['-i', a.demo,
              '-ss', str(a.pov_start), '-t', str(a.pov_length), '-i', a.pov,
              '-loop', '1', '-framerate', str(FPS), '-t', '6', '-i', str(tmp / 'round2.png'),
              '-loop', '1', '-framerate', str(FPS), '-t', str(a.pov_length), '-i', str(tmp / 'pov.png')]
    norm = f'scale={W}:{H}:flags=lanczos,fps={FPS},format=yuv420p,setsar=1,settb=1/{FPS}'
    fade = lambda length: f'fade=t=in:st=0:d=0.3:color=0xFBFBF8,fade=t=out:st={length - 0.3}:d=0.3:color=0xFBFBF8'
    g = [
        # title + diagram (0-6 s), diagram held 4 s more, rest of diagram (6-7 s)
        f'[0:v]trim=0:6,setpts=PTS-STARTPTS,{norm}[a]',
        f'[0:v]trim=start=6:duration=0.04,setpts=PTS-STARTPTS,{norm},tpad=stop_mode=clone:stop_duration=4[b]',
        f'[0:v]trim=6:7,setpts=PTS-STARTPTS,{norm}[c]',
        # participant's view, full screen, with label
        f'[1:v]setpts=PTS-STARTPTS,{norm}[pv]',
        f'[3:v]format=rgba,scale={W}:{H},fps={FPS}[lb]',
        f'[pv][lb]overlay=0:0:shortest=1,{fade(a.pov_length)},format=yuv420p[d]',
        # one complete trial per condition, LiDAR, viewpoints (7-66.92 s)
        f'[0:v]trim=7:66.92,setpts=PTS-STARTPTS,{norm}[e]',
        f'[2:v]{norm},fade=t=in:st=0:d=0.3:color=0xFBFBF8[f]',
    ]
    parts = ['a', 'b', 'c', 'd', 'e', 'f']
    if a.ros_clip:
        header(tmp / 'ros.png', 'ROS 2 running live (screen recording)',
               'left: Gazebo, camera follows the robot  ·  right: ros2 node list, /follower/gap in metres')
        n = sum(1 for x in inputs if x == '-i')
        inputs += ['-ss', str(a.ros_start), '-t', str(a.ros_length), '-i', a.ros_clip,
                   '-loop', '1', '-framerate', str(FPS), '-t', str(a.ros_length), '-i', str(tmp / 'ros.png')]
        g += [f'[{n}:v]setpts=PTS-STARTPTS,crop={a.ros_crop},scale={W}:{H - 60}:force_original_aspect_ratio=decrease,'
              f'pad={W}:{H - 60}:(ow-iw)/2:(oh-ih)/2:color=0xFBFBF8,fps={FPS}[rv]',
              f'[{n + 1}:v]fps={FPS},format=yuv420p[rh]',
              f'[rh][rv]vstack,{norm},{fade(a.ros_length)}[ros]']
        parts.insert(3, 'ros')   # after the diagram, before the participant view
    if a.round2_clip:
        n = sum(1 for x in inputs if x == '-i')
        inputs += ['-ss', str(a.round2_clip_start), '-t', '8', '-i', a.round2_clip]
        g.append(f'[{n}:v]setpts=PTS-STARTPTS,{norm},{fade(8)}[r2]')
        parts.append('r2')
    g.append(''.join(f'[{x}]' for x in parts) + f'concat=n={len(parts)}:v=1:a=0[out]')
    cmd = ['ffmpeg', '-y', '-v', 'error', *inputs, '-filter_complex', ';'.join(g), '-map', '[out]',
           '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '23', '-pix_fmt', 'yuv420p',
           '-movflags', '+faststart', a.out]
    subprocess.run(cmd, check=True)
print('written', a.out)
