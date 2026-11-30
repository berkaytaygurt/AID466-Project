#!/usr/bin/env python3
"""Follow a walking actor in 2-D using odometry and its recorded breadcrumb path."""
from collections import deque
import math
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


class HospitalFollower(Node):
    def __init__(self):
        super().__init__('follower_node')
        defaults = {'target_gap': 1.2, 'robot_front': 0.70, 'person_radius': 0.225,
                    'kp_gap': 2.0, 'lookahead': 0.70, 'v_max': 1.15, 'w_max': 1.3,
                    'enabled': True}
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.add_on_set_parameters_callback(self.validate)
        self.person = self.robot = None
        self.path = deque(maxlen=1000)
        self.person_time = self.robot_time = -1.0
        self.steady_since = None
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.gap_pub = self.create_publisher(Float64, '/follower/gap', 10)
        self.error_pub = self.create_publisher(Float64, '/follower/gap_error', 10)
        self.steady_pub = self.create_publisher(Bool, '/follower/steady', 10)
        self.cross_pub = self.create_publisher(Float64, '/follower/cross_track', 10)
        self.create_subscription(Odometry, '/person/odom', self.on_person, 10)
        self.create_subscription(Odometry, '/robot/odom', self.on_robot, 10)
        self.create_timer(0.02, self.update)
        self.get_logger().info('Hospital 2-D follower started; surface gap is centre distance minus footprint offsets.')

    def validate(self, parameters):
        for p in parameters:
            if p.name == 'enabled':
                if type(p.value) is not bool:
                    return SetParametersResult(successful=False, reason='enabled must be boolean')
            elif p.name in ('target_gap', 'robot_front', 'person_radius', 'kp_gap', 'lookahead', 'v_max', 'w_max'):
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
            return
        pp, rp = self.person.pose.pose, self.robot.pose.pose
        dx, dy = pp.position.x-rp.position.x, pp.position.y-rp.position.y
        gap = math.hypot(dx, dy) - self.get_parameter('robot_front').value - self.get_parameter('person_radius').value
        error = gap-self.get_parameter('target_gap').value
        speed = max(0.0, self.person.twist.twist.linear.x)
        lookahead = self.get_parameter('lookahead').value
        tx, ty, cross = self.pursuit(rp.position.x, rp.position.y, lookahead)
        heading = yaw(rp.orientation)
        alpha = math.atan2(ty-rp.position.y, tx-rp.position.x)-heading
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        linear = clamp(speed+self.get_parameter('kp_gap').value*error, 0, self.get_parameter('v_max').value)
        linear *= max(0.0, math.cos(alpha))
        length = max(0.15, math.hypot(tx-rp.position.x, ty-rp.position.y))
        angular = 2*linear*math.sin(alpha)/length
        if abs(alpha) > 0.8:
            angular = 1.8*alpha
        if speed < 0.01 and error < -0.02:
            # Permit restoring a larger gap after the person has stopped.
            linear = max(-0.25, 0.7*error)
            delta = yaw(pp.orientation)-heading
            angular = 1.5*math.atan2(math.sin(delta), math.cos(delta))
        elif speed < 0.01 and abs(error) < 0.015:
            linear = angular = 0.0
        command.linear.x = float(linear)
        command.angular.z = float(clamp(angular, -self.get_parameter('w_max').value, self.get_parameter('w_max').value))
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
