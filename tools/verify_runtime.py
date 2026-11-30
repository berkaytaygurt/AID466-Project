#!/usr/bin/env python3
"""Check live simulation topics and save camera frames from the container."""
import json
import os
from pathlib import Path
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Float64

rclpy.init()
node = rclpy.create_node('aid466_install_verification')
bridge = CvBridge()
seen = {}
images = {}
captured_at = {}
subscriptions = []


def receive(name, message):
    if isinstance(message, Image):
        # Update snapshots at most once per second.
        if time.monotonic() - captured_at.get(name, 0) >= 1:
            images[name] = bridge.imgmsg_to_cv2(message, 'bgr8')
            captured_at[name] = time.monotonic()
        seen[name] = [message.width, message.height]
    elif isinstance(message, Odometry):
        seen[name] = [message.pose.pose.position.x, message.pose.pose.position.y]
    elif isinstance(message, LaserScan):
        seen[name] = len(message.ranges)
    else:
        seen[name] = message.data


for name, topic, message_type in [
    ('person_camera', '/person/rear_cam/image_raw', Image),
    ('overview_camera', '/overview_cam/image_raw', Image),
    ('robot_camera', '/robot/camera/image_raw', Image),
    ('person_odom', '/person/odom', Odometry),
    ('robot_odom', '/robot/odom', Odometry),
    ('lidar', '/scan', LaserScan),
    ('gap', '/follower/gap', Float64),
    ('steady', '/follower/steady', Bool),
]:
    subscriptions.append(node.create_subscription(
        message_type, topic, lambda msg, key=name: receive(key, msg), 10))

expected = len(subscriptions)
deadline = time.monotonic() + 90
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.2)
    if len(seen) == expected and seen.get('steady'):
        break

output = Path(os.path.expanduser('~/ros2_ws/results/verification'))
output.mkdir(parents=True, exist_ok=True)
for name, frame in images.items():
    if not cv2.imwrite(str(output / (name + '.png')), frame):
        raise RuntimeError('Camera frame could not be saved: ' + name)
result = {'received': seen, 'all_topics_received': len(seen) == expected,
          'steady_reached': bool(seen.get('steady')),
          'target_gap': 1.2,
          'gap_within_4cm': abs(seen.get('gap', 999) - 1.2) < 0.04}
(output / 'runtime.json').write_text(json.dumps(result, indent=2) + '\n')
print(json.dumps(result, indent=2), flush=True)
node.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if result['all_topics_received'] and result['steady_reached']
                 and result['gap_within_4cm'] else 1)
