#!/usr/bin/env python3
"""Follow a walking actor in 2-D using odometry.

follow_mode selects only the steering target; gap and speed rules are shared:
  path    steer along the person's recorded breadcrumb path (default)
  direct  steer towards the person's current position

Yielding: pedestrians on /pedestrians/odom that are about to cross in front of the
robot limit its speed so that it stops yield_margin before their path. After that
the robot speeds up with at most accel_limit until the target gap is restored, and
also slows down with at most accel_limit while it closes in on the person again.
yield_style 'smooth' uses these parameters; 'late' brakes late and hard and speeds up
abruptly (LATE_YIELD), but still stops before the pedestrian's path.
Without pedestrians the behaviour is unchanged.

Oncoming people (avoid_style): 'early' (default) keeps following the person's path, so
the robot moves aside together with the person, well in time. 'late' drives straight on
until an oncoming pedestrian in its lane is avoid_distance away from its front, and only
then turns sharply onto the person's path. Nothing else changes.

LiDAR brake (lidar_brake, off by default): uses only /scan. The nearest point in the
strip straight ahead of the robot limits the forward speed so that it stops
lidar_stop before it. It stops the robot but does not steer around obstacles. If
no scan arrives for 0.5 s, the robot does not drive forward.
"""
from collections import deque
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


LATE_YIELD = (0.2, 2.5)   # stop margin [m], acceleration [m/s^2]


class HospitalFollower(Node):
    def __init__(self):
        super().__init__('follower_node')
        defaults = {'target_gap': 1.2, 'robot_front': 0.70, 'person_radius': 0.225,
                    'kp_gap': 2.0, 'lookahead': 0.70, 'v_max': 1.15, 'w_max': 1.3,
                    'enabled': True, 'follow_mode': 'path', 'kp_direct': 2.0,
                    'yield_enabled': True, 'yield_horizon': 3.5, 'yield_margin': 0.5,
                    'yield_half_width': 0.85, 'accel_limit': 0.6, 'yield_style': 'smooth',
                    'lidar_brake': False, 'lidar_x': 0.30, 'lidar_half_width': 0.40,
                    'lidar_stop': 0.25, 'lidar_decel': 2.5,
                    'avoid_style': 'early', 'avoid_distance': 1.8, 'avoid_range': 8.0,
                    'avoid_w_max': 2.5}
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.add_on_set_parameters_callback(self.validate)
        self.person = self.robot = None
        self.path = deque(maxlen=1000)
        self.person_time = self.robot_time = -1.0
        self.pedestrians = {}      # name -> (receive time, Odometry)
        self.obstacle, self.scan_time = float('inf'), -1.0   # LiDAR: free distance ahead, stamp
        self.poses = deque(maxlen=60)                        # recent robot (stamp, x, y)
        self.avoiding = None       # late avoidance: [pedestrian, x, y, heading, turning]
        self.recovering = False    # limit acceleration until the gap is restored
        self.last_linear, self.last_update = 0.0, None
        self.steady_since = None
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.gap_pub = self.create_publisher(Float64, '/follower/gap', 10)
        self.error_pub = self.create_publisher(Float64, '/follower/gap_error', 10)
        self.steady_pub = self.create_publisher(Bool, '/follower/steady', 10)
        self.cross_pub = self.create_publisher(Float64, '/follower/cross_track', 10)
        self.create_subscription(Odometry, '/person/odom', self.on_person, 10)
        self.create_subscription(Odometry, '/robot/odom', self.on_robot, 10)
        self.create_subscription(Odometry, '/pedestrians/odom', self.on_pedestrian, 20)
        self.yield_pub = self.create_publisher(Bool, '/follower/yielding', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.lidar_pub = self.create_publisher(Float64, '/follower/lidar_distance', 10)
        self.brake_pub = self.create_publisher(Bool, '/follower/lidar_braking', 10)
        self.create_timer(0.02, self.update)
        self.get_logger().info('Hospital 2-D follower started; surface gap is centre distance minus footprint offsets.')

    def validate(self, parameters):
        for p in parameters:
            if p.name in ('enabled', 'yield_enabled', 'lidar_brake'):
                if type(p.value) is not bool:
                    return SetParametersResult(successful=False, reason=f'{p.name} must be boolean')
            elif p.name == 'yield_style':
                if p.value not in ('smooth', 'late'):
                    return SetParametersResult(successful=False, reason='yield_style must be smooth or late')
            elif p.name == 'avoid_style':
                if p.value not in ('early', 'late'):
                    return SetParametersResult(successful=False, reason='avoid_style must be early or late')
            elif p.name == 'follow_mode':
                if p.value not in ('path', 'direct'):
                    return SetParametersResult(successful=False, reason='follow_mode must be path or direct')
            elif p.name in ('target_gap', 'robot_front', 'person_radius', 'kp_gap', 'kp_direct', 'lookahead', 'v_max', 'w_max',
                            'yield_horizon', 'yield_margin', 'yield_half_width', 'accel_limit',
                            'lidar_x', 'lidar_half_width', 'lidar_stop', 'lidar_decel',
                            'avoid_distance', 'avoid_range', 'avoid_w_max'):
                if type(p.value) not in (int, float) or not math.isfinite(p.value) or p.value <= 0:
                    return SetParametersResult(successful=False, reason=f'{p.name} must be positive and finite')
        return SetParametersResult(successful=True)

    def on_person(self, msg):
        p = msg.pose.pose.position
        heading = yaw(msg.pose.pose.orientation)
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.person_time > t or (self.path and math.hypot(p.x-self.path[-1][0], p.y-self.path[-1][1]) > 2.0):
            self.path.clear()
            self.steady_since = None
        if not self.path:
            # Seed the straight approach so the initial robot pose lies on a known path.
            for i in range(121):
                distance = (120-i)*0.05
                self.path.append((p.x-distance*math.cos(heading), p.y-distance*math.sin(heading)))
        elif math.hypot(p.x-self.path[-1][0], p.y-self.path[-1][1]) >= 0.025:
            self.path.append((p.x, p.y))
        self.person = msg
        self.person_time = t

    def on_robot(self, msg):
        self.robot = msg
        self.robot_time = self.get_clock().now().nanoseconds * 1e-9
        t = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if self.poses and t < self.poses[-1][0]:
            self.poses.clear()   # simulation was reset
        self.poses.append((t, msg.pose.pose.position.x, msg.pose.pose.position.y))

    def on_pedestrian(self, msg):
        self.pedestrians[msg.child_frame_id] = (self.get_clock().now().nanoseconds * 1e-9, msg)

    def on_scan(self, msg):
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + msg.angle_increment*np.arange(len(ranges))
        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        forward = ranges[valid]*np.cos(angles[valid])
        side = ranges[valid]*np.sin(angles[valid])
        lane = (forward > 0) & (np.abs(side) <= self.get_parameter('lidar_half_width').value)
        # Distance from the robot's front edge, like the following gap.
        offset = self.get_parameter('lidar_x').value-self.get_parameter('robot_front').value
        self.obstacle = max(0.0, float(forward[lane].min())+offset) if lane.any() else float('inf')
        self.scan_time = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.lidar_pub.publish(Float64(data=self.obstacle))

    def lidar_limit(self, now):
        """Highest forward speed that still stops lidar_stop before the nearest point."""
        age = now-self.scan_time
        if self.scan_time < 0 or not -0.1 <= age < 0.5 or not self.poses:
            return 0.0
        # Distance driven since the scan: odometry, then the last command up to now.
        t, x, y = np.array(self.poses).T
        travelled = (math.hypot(x[-1]-np.interp(self.scan_time, t, x),
                                y[-1]-np.interp(self.scan_time, t, y)) +
                     max(0.0, self.last_linear)*clamp(now-t[-1], 0.0, 0.1))
        free = max(0.0, self.obstacle-travelled-self.get_parameter('lidar_stop').value)
        return math.sqrt(2*self.get_parameter('lidar_decel').value*free)

    def yield_settings(self):
        if self.get_parameter('yield_style').value == 'late':
            return LATE_YIELD
        return self.get_parameter('yield_margin').value, self.get_parameter('accel_limit').value

    def yield_limit(self, now, pose, heading):
        """Highest speed that still stops before a pedestrian about to cross ahead."""
        front = self.get_parameter('robot_front').value
        radius = self.get_parameter('person_radius').value
        half = self.get_parameter('yield_half_width').value
        horizon = self.get_parameter('yield_horizon').value
        margin, accel = self.yield_settings()
        c, s = math.cos(heading), math.sin(heading)
        limit = float('inf')
        for name, (received, msg) in self.pedestrians.items():
            if not 0 <= now-received < 0.4:
                continue
            if self.avoiding and name == self.avoiding[0]:
                continue   # handled by steering, see late_avoid
            p, v = msg.pose.pose, msg.twist.twist.linear.x
            dx, dy = p.position.x-pose.position.x, p.position.y-pose.position.y
            ahead, side = dx*c+dy*s, -dx*s+dy*c
            direction = yaw(p.orientation)-heading
            v_ahead, v_side = v*math.cos(direction), v*math.sin(direction)
            if abs(side) <= half:
                wait = 0.0
            elif side*v_side < 0 and abs(v_side) > 0.1:
                wait = (abs(side)-half)/abs(v_side)   # time until they enter the robot's lane
            else:
                continue
            crossing = ahead+v_ahead*wait
            # A crossing point beside or behind the robot cannot be cleared by braking.
            if wait > horizon or crossing < front:
                continue
            free = max(0.0, crossing-radius-front-margin)
            limit = min(limit, math.sqrt(2*accel*free))
        return limit

    def late_avoid(self, now, pose, heading):
        """Update the late-avoidance state; return the straight-on target, if still waiting."""
        if self.avoiding is None:
            c, s = math.cos(heading), math.sin(heading)
            for name, (received, msg) in self.pedestrians.items():
                p = msg.pose.pose
                dx, dy = p.position.x-pose.position.x, p.position.y-pose.position.y
                if (0 <= now-received < 0.4 and msg.twist.twist.linear.x > 0.1 and
                        math.cos(yaw(p.orientation)-heading) < -0.9 and
                        0 < dx*c+dy*s < self.get_parameter('avoid_range').value and
                        abs(-dx*s+dy*c) <= self.get_parameter('yield_half_width').value):
                    self.avoiding = [name, pose.position.x, pose.position.y, heading, False]
                    break
        if self.avoiding is None:
            return None
        name, x0, y0, line, turning = self.avoiding
        received, msg = self.pedestrians[name]
        c, s = math.cos(line), math.sin(line)
        ahead = ((msg.pose.pose.position.x-pose.position.x)*c +
                 (msg.pose.pose.position.y-pose.position.y)*s)
        if not 0 <= now-received < 0.4 or ahead < -1.0:
            self.avoiding = None   # the pedestrian has passed
            return None
        free = ahead-self.get_parameter('robot_front').value-self.get_parameter('person_radius').value
        if turning or free <= self.get_parameter('avoid_distance').value:
            self.avoiding[4] = True
            return None
        along = ((pose.position.x-x0)*c+(pose.position.y-y0)*s +
                 self.get_parameter('lookahead').value)
        return x0+along*c, y0+along*s

    def pursuit(self, x, y, lookahead):
        points = list(self.path)
        best = (float('inf'), 0, 0, x, y)
        for i, (a, b) in enumerate(zip(points, points[1:])):
            dx, dy = b[0]-a[0], b[1]-a[1]
            length2 = dx*dx+dy*dy
            if length2 < 1e-10:
                continue
            u = clamp(((x-a[0])*dx+(y-a[1])*dy)/length2, 0, 1)
            px, py = a[0]+u*dx, a[1]+u*dy
            d2 = (x-px)**2+(y-py)**2
            if d2 < best[0]:
                best = (d2, i, u, px, py)
        cross, i, u, px, py = best
        remaining = lookahead
        for b in points[i+1:]:
            length = math.hypot(b[0]-px, b[1]-py)
            if length >= remaining and length > 0:
                return (px+(b[0]-px)*remaining/length, py+(b[1]-py)*remaining/length, math.sqrt(cross))
            remaining -= length
            px, py = b
        return px, py, math.sqrt(cross)

    def update(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        command = Twist()
        if (not self.person or not self.robot or not self.get_parameter('enabled').value
                or not 0 <= now-self.person_time < 0.4 or not 0 <= now-self.robot_time < 0.4):
            self.cmd.publish(command)
            self.last_linear, self.last_update = 0.0, now
            return
        pp, rp = self.person.pose.pose, self.robot.pose.pose
        dx, dy = pp.position.x-rp.position.x, pp.position.y-rp.position.y
        gap = math.hypot(dx, dy) - self.get_parameter('robot_front').value - self.get_parameter('person_radius').value
        error = gap-self.get_parameter('target_gap').value
        speed = max(0.0, self.person.twist.twist.linear.x)
        lookahead = self.get_parameter('lookahead').value
        direct = self.get_parameter('follow_mode').value == 'direct'
        # The path distance is published in both modes; only the target differs.
        tx, ty, cross = self.pursuit(rp.position.x, rp.position.y, lookahead)
        if direct:
            tx, ty = pp.position.x, pp.position.y
        heading = yaw(rp.orientation)
        if self.get_parameter('avoid_style').value == 'late':
            straight = self.late_avoid(now, rp, heading)
            if straight:
                tx, ty = straight
        alpha = math.atan2(ty-rp.position.y, tx-rp.position.x)-heading
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        linear = clamp(speed+self.get_parameter('kp_gap').value*error, 0, self.get_parameter('v_max').value)
        linear *= max(0.0, math.cos(alpha))
        yielding = False
        if self.get_parameter('yield_enabled').value and self.pedestrians:
            limit = self.yield_limit(now, rp, heading)
            yielding = limit < linear
            linear = min(linear, limit)
        if yielding:
            self.recovering = True
        elif self.recovering and abs(error) < 0.05:
            self.recovering = False
        if self.recovering:
            dt = max(0.0, now-self.last_update) if self.last_update is not None else 0.0
            accel, kp = self.yield_settings()[1], self.get_parameter('kp_gap').value
            linear = min(linear, max(0.0, self.last_linear)+accel*dt)
            # Catching up: above this error, kp_gap alone would brake harder than accel.
            if error > accel/kp**2:
                linear = min(linear, speed+math.sqrt(2*accel*(error-accel/(2*kp**2))))
        braking = False
        if self.get_parameter('lidar_brake').value:
            limit = self.lidar_limit(now)
            braking = limit < linear
            if braking:
                linear = limit
                self.recovering = True   # start again gradually
        length = max(0.15, math.hypot(tx-rp.position.x, ty-rp.position.y))
        if direct:
            angular = self.get_parameter('kp_direct').value*alpha
        else:
            angular = 2*linear*math.sin(alpha)/length
        if abs(alpha) > 0.8:
            angular = 1.8*alpha
        if speed < 0.01 and error < -0.02:
            # Permit restoring a larger gap after the person has stopped.
            linear = max(-0.25, 0.7*error)
            delta = alpha if direct else yaw(pp.orientation)-heading
            angular = 1.5*math.atan2(math.sin(delta), math.cos(delta))
        elif speed < 0.01 and abs(error) < 0.015:
            linear = angular = 0.0
        self.last_linear, self.last_update = float(linear), now
        self.yield_pub.publish(Bool(data=yielding))
        self.brake_pub.publish(Bool(data=braking))
        command.linear.x = float(linear)
        turning = self.avoiding is not None and self.avoiding[4]
        w_max = self.get_parameter('avoid_w_max' if turning else 'w_max').value
        command.angular.z = float(clamp(angular, -w_max, w_max))
        self.cmd.publish(command)
        self.gap_pub.publish(Float64(data=float(gap)))
        self.error_pub.publish(Float64(data=float(error)))
        self.cross_pub.publish(Float64(data=float(cross)))
        if abs(error) < 0.04:
            if self.steady_since is None:
                self.steady_since = now
        else:
            self.steady_since = None
        self.steady_pub.publish(Bool(data=self.steady_since is not None and now-self.steady_since >= 2.0))


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = HospitalFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
