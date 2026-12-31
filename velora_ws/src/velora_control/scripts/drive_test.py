#!/usr/bin/env python3
"""Drive 1 m, turn 90 degrees, then compare wheel odometry with Gazebo's true pose."""
import math
import sys

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter

MAX_POSITION_ERROR = 0.03            # m
MAX_YAW_ERROR = math.radians(3.0)


def pose2d(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def relative(start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(end[2] - start[2])


class DriveTest(Node):

    def __init__(self):
        super().__init__('drive_test', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.poses = {}
        self.create_subscription(Odometry, '/odom', lambda m: self.store('odom', m), 10)
        self.create_subscription(Odometry, '/ground_truth/odom', lambda m: self.store('truth', m), 10)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)

    def store(self, key, msg):
        self.poses[key] = pose2d(msg)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def run_until(self, done, timeout, v=0.0, w=0.0):
        """Publish (v, w) until done() or until timeout seconds of simulated time."""
        msg = Twist()
        msg.linear.x, msg.angular.z = v, w
        while self.now() == 0.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        end = self.now() + timeout
        while self.now() < end:
            self.cmd.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            if done():
                return True
        return False

    def report(self, label, start):
        """Print displacement since start; return position (m) and yaw (rad) odometry errors."""
        odom, truth = (relative(start[k], self.poses[k]) for k in ('odom', 'truth'))
        for name, (x, y, yaw) in (('odometry', odom), ('true pose', truth)):
            print(f'{label}: {name:9s} x={x:+.4f} m  y={y:+.4f} m  yaw={math.degrees(yaw):+.2f} deg')
        d = math.hypot(odom[0] - truth[0], odom[1] - truth[1])
        a = abs(wrap(odom[2] - truth[2]))
        print(f'{label}: odometry error {d * 1000:.1f} mm, {math.degrees(a):.2f} deg')
        return d, a

    def run(self):
        if not self.run_until(lambda: len(self.poses) == 2, 20.0):
            print(f'FAIL: missing topics, received only {sorted(self.poses)}')
            return False
        start = dict(self.poses)

        def travelled():
            return relative(start['odom'], self.poses['odom'])

        ok = self.run_until(lambda: travelled()[0] >= 0.95, 15.0, v=0.25)
        self.run_until(lambda: False, 1.5)
        self.report('after 1 m', start)
        ok &= self.run_until(lambda: travelled()[2] >= math.radians(85), 15.0, w=0.6)
        self.run_until(lambda: False, 1.5)
        if not ok:
            print('FAIL: a motion timed out')
        d, a = self.report('after turn', start)
        ok = ok and d < MAX_POSITION_ERROR and a < MAX_YAW_ERROR
        print('PASS' if ok else 'FAIL')
        return ok


def main():
    rclpy.init()
    node, ok = DriveTest(), False
    try:
        ok = node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        print('interrupted: the base stops by itself after cmd_vel_timeout')
    finally:
        if rclpy.ok():
            node.cmd.publish(Twist())
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
