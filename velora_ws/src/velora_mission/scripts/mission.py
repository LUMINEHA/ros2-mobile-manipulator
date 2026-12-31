#!/usr/bin/env python3
"""VELORA's mission, one step after the other.

Drive to the target, open the wings, take the object, store it inside, close the wings,
turn around, drive back, put the object down on the delivery stand, then return to the first spot
and face the starting direction again.

The robot only uses its own sensors (/odom and /joint_states). Gazebo's true positions
(/ground_truth/...) are read just to measure how good the result is.
"""
import math
import sys

from arm_kinematics import (ARM_X, FOLDED, inverse, lift_waypoints, RAISED, reach_waypoints,
                            WING_OPEN)
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['arm_yaw_joint', 'arm_shoulder_joint', 'arm_elbow_joint']
WINGS = ['left_wing_joint', 'right_wing_joint']
FINGERS = ['left_finger_joint', 'right_finger_joint']
FINGER_CLOSED = 0.017          # each finger would stop here if the gripper were empty
FINGER_OPENING = 0.070         # distance between the fingers when open
OBJECT_WIDTH = 0.040


class MissionError(Exception):
    """A step failed: stop and explain instead of continuing blindly."""


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, limit):
    return max(-limit, min(limit, value))


def read_pose(msg):
    """x, y, height, heading and tilt from an odometry message."""
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    tilt = math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x**2 + q.y**2))))
    return p.x, p.y, p.z, yaw, tilt


class Mission(Node):

    def __init__(self):
        super().__init__('mission')
        self.target = self.declare_parameter('target', [2.0, 0.0]).value
        self.object = self.declare_parameter('object', [2.29, 0.0, 0.20]).value
        self.delivery = self.declare_parameter('delivery', [-0.65, 0.0, 0.20]).value
        self.backup = self.declare_parameter('backup_distance', 0.25).value
        self.cruise = self.declare_parameter('cruise_speed', 0.30).value
        self.turn_speed = self.declare_parameter('turn_speed', 0.8).value
        self.start_delay = self.declare_parameter('start_delay', 0.0).value

        self.odom = self.truth = self.object_truth = None
        self.joints, self.max_tilt = {}, 0.0
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.create_subscription(Odometry, '/ground_truth/object', self.on_object, 10)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.controllers = {
            name: ActionClient(self, FollowJointTrajectory, f'/{name}/follow_joint_trajectory')
            for name in ('arm_controller', 'wings_controller', 'gripper_controller')}

    # --- what the robot receives -------------------------------------------------------------
    def on_odom(self, msg):
        self.odom = read_pose(msg)

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def on_truth(self, msg):
        self.truth = read_pose(msg)
        self.max_tilt = max(self.max_tilt, self.truth[4])

    def on_object(self, msg):
        self.object_truth = read_pose(msg)

    # --- small helpers -----------------------------------------------------------------------
    def say(self, text):
        self.get_logger().info(text)

    def seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, duration):
        end = self.seconds() + duration
        while self.seconds() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def drive(self, v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.cmd.publish(msg)
        rclpy.spin_once(self, timeout_sec=0.05)

    def move(self, controller, names, points, seconds):
        """Send a joint trajectory and wait until it is finished. seconds: time of each point."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        clock = 0.0
        for positions, step in zip(points, seconds):
            clock += step
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=[float(p) for p in positions],
                time_from_start=Duration(sec=int(clock), nanosec=int((clock % 1) * 1e9))))
        client = self.controllers[controller]
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=10.0)
        if not sent.done() or not sent.result().accepted:
            raise MissionError(f'{controller} refused the movement')
        done = sent.result().get_result_async()
        rclpy.spin_until_future_complete(self, done, timeout_sec=10.0 + 10.0 * clock)
        if not done.done() or done.result().result.error_code != 0:
            raise MissionError(f'{controller} did not finish the movement')
        self.wait(0.4)

    def check_joints(self, names, goal, tolerance, what):
        error = max(abs(self.joints[n] - g) for n, g in zip(names, goal))
        if error > tolerance:
            raise MissionError(f'{what}: a joint is {error:.3f} away from its goal')

    # --- driving -----------------------------------------------------------------------------
    def turn_to(self, heading):
        """Turn on the spot until the robot faces `heading`."""
        end = self.seconds() + 25.0
        while self.seconds() < end:
            error = wrap(heading - self.odom[3])
            if abs(error) < math.radians(0.15):
                break
            speed = min(self.turn_speed, max(0.03, 2.0 * abs(error)))
            self.drive(0.0, math.copysign(speed, error))
        else:
            raise MissionError('turning took too long')
        self.stop()

    def drive_to(self, x, y, reverse=False):
        """Face the point (or turn the back to it), then drive to it in a straight line."""
        sign = -1.0 if reverse else 1.0
        heading = math.atan2(sign * (y - self.odom[1]), sign * (x - self.odom[0]))
        self.turn_to(heading)
        start = self.odom[:2]
        length = math.hypot(x - start[0], y - start[1])
        ux, uy = (x - start[0]) / length, (y - start[1]) / length
        end = self.seconds() + 15.0 + 2 * length / self.cruise
        while self.seconds() < end:
            dx, dy = x - self.odom[0], y - self.odom[1]
            remaining = dx * ux + dy * uy                    # distance left along the line
            sideways = ux * (self.odom[1] - start[1]) - uy * (self.odom[0] - start[0])
            if remaining < 0.002:
                break
            speed = min(self.cruise, max(0.015, 1.2 * remaining))
            turn = 1.5 * wrap(heading - self.odom[3]) - sign * 2.0 * sideways
            self.drive(sign * speed, clamp(turn, 0.5))
        else:
            raise MissionError('driving took too long')
        self.stop()

    def stop(self):
        for _ in range(5):
            self.drive(0.0, 0.0)
        self.wait(0.5)

    # --- wings, arm and gripper ----------------------------------------------------------------
    def wings(self, angle):
        self.move('wings_controller', WINGS, [(angle, angle)], [2.5])
        self.check_joints(WINGS, (angle, angle), 0.05, 'wings')

    def arm(self, points, seconds):
        self.move('arm_controller', ARM, points, seconds)
        self.check_joints(ARM, points[-1], 0.03, 'arm')

    def fingers(self, position):
        self.move('gripper_controller', FINGERS, [(position, position)], [1.0])

    def between_fingers(self):
        """Distance between the two fingers, from the joint sensors."""
        return FINGER_OPENING - sum(self.joints[n] for n in FINGERS)

    def holding(self):
        """True if something as wide as the object keeps the fingers apart (empty: 36 mm)."""
        return abs(self.between_fingers() - OBJECT_WIDTH) < 0.002

    def grip(self):
        self.fingers(FINGER_CLOSED)
        end = self.seconds() + 3.0
        while not self.holding() and self.seconds() < end:      # let the fingers settle
            self.wait(0.1)
        width = self.between_fingers() * 1000
        if not self.holding():
            raise MissionError(f'no object in the gripper (fingers {width:.1f} mm apart)')
        self.say(f'     Object caught: fingers stopped {width:.1f} mm apart')

    def aim(self, point):
        """Distance and direction from the arm to a point, using the odometry."""
        x, y, _, heading, _ = self.odom
        dx = point[0] - (x + ARM_X * math.cos(heading))
        dy = point[1] - (y + ARM_X * math.sin(heading))
        distance, yaw = math.hypot(dx, dy), wrap(math.atan2(dy, dx) - heading)
        try:
            inverse(distance, point[2])
        except ValueError as error:
            raise MissionError(f'the arm cannot reach this point: {error}') from error
        return distance, point[2], yaw

    def pick_up(self):
        goal = self.aim(self.object)
        near, around = reach_waypoints(*goal)
        lift = lift_waypoints(*goal)
        self.say('5/15 The arm comes out and reaches the object')
        self.fingers(0.0)
        self.arm([RAISED], [2.5])
        self.arm(near, [2.0])
        self.arm(around, [0.3] * len(around))
        self.say('6/15 The gripper closes')
        self.grip()
        self.say('7/15 The arm brings the object inside the body')
        self.arm(lift, [0.35] * len(lift))
        self.arm([RAISED], [2.0])
        self.arm([FOLDED], [2.5])
        if not self.holding():
            raise MissionError('the object was lost on the way')

    def put_down(self):
        """The pick-up path in the opposite direction."""
        distance, height, yaw = self.aim(self.delivery)
        goal = (distance, height + 0.002, yaw)                 # let it drop the last 2 mm
        near, around = reach_waypoints(*goal)
        down = lift_waypoints(*goal)[::-1][1:] + [around[-1]]
        self.arm([RAISED], [2.5])
        self.arm([lift_waypoints(*goal)[-1]], [2.0])
        self.arm(down, [0.4] * len(down))
        self.fingers(0.0)
        back = around[::-1][1:] + near
        self.arm(back, [0.3] * len(back))
        self.arm([RAISED], [2.0])
        self.arm([FOLDED], [2.5])

    # --- the sequence ---------------------------------------------------------------------------
    def wait_until_ready(self):
        self.say('Waiting for the robot and its controllers...')
        for name, client in self.controllers.items():
            if not client.wait_for_server(timeout_sec=90.0):
                raise MissionError(f'{name} is not running')
        for _ in range(600):
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.odom and self.truth and self.object_truth and len(self.joints) >= 9:
                break
        else:
            raise MissionError('no data from /odom, /joint_states or Gazebo')
        self.wait(1.0)

    def run(self):
        self.wait_until_ready()
        home, home_truth = self.odom, self.truth
        if math.hypot(home[0], home[1]) > 0.05 or abs(home[3]) > 0.05:
            raise MissionError('the robot is not on its first spot: restart the simulation')
        if self.start_delay > 0:
            self.say(f'Starting in {self.start_delay:.0f} seconds')
            self.wait(self.start_delay)
        self.say('1/15 Everything is ready: leaving the first spot')
        self.max_tilt = 0.0

        self.say('2/15 Driving to the target')
        self.drive_to(*self.target)
        arrival = math.hypot(self.truth[0] - home_truth[0] - self.target[0],
                             self.truth[1] - home_truth[1] - self.target[1])
        self.say(f'3/15 Arrived at the target, {arrival * 1000:.1f} mm from its centre')

        self.say('4/15 The wings open')
        self.wings(WING_OPEN)
        self.pick_up()
        self.say('8/15 The wings close')
        self.wings(0.0)

        self.say('9/15 Moving back a little, then turning 180 degrees')
        x, y, _, heading, _ = self.odom
        self.drive_to(x - self.backup * math.cos(heading), y - self.backup * math.sin(heading),
                      reverse=True)
        self.turn_to(math.atan2(home[1] - self.odom[1], home[0] - self.odom[0]))
        self.say('10/15 Driving back to the delivery stand')
        reach = math.hypot(self.object[0] - self.target[0], self.object[1] - self.target[1])
        dx, dy = self.delivery[0] - self.odom[0], self.delivery[1] - self.odom[1]
        part = 1 - reach / math.hypot(dx, dy)              # stop at the same distance as before
        self.drive_to(self.odom[0] + part * dx, self.odom[1] + part * dy)
        self.say('11/15 The wings open')
        self.wings(WING_OPEN)
        self.say('12/15 The arm puts the object down')
        self.put_down()
        self.say('13/15 The wings close')
        self.wings(0.0)
        self.say('14/15 Moving back to the first spot')
        self.drive_to(home[0], home[1], reverse=True)
        self.say('15/15 Turning 180 degrees to face the starting direction')
        self.turn_to(home[3])
        self.wait(1.0)

        back = math.hypot(self.truth[0] - home_truth[0], self.truth[1] - home_truth[1])
        angle = abs(math.degrees(wrap(self.truth[3] - home_truth[3])))
        placed = math.hypot(self.object_truth[0] - self.delivery[0],
                            self.object_truth[1] - self.delivery[1])
        delivered = placed < 0.04 and abs(self.object_truth[2] - self.delivery[2]) < 0.005
        self.say('----------------- RESULTS (measured with the true positions) -----------------')
        self.say(f'Error on arrival at the target : {arrival * 1000:6.1f} mm')
        self.say(f'Error back on the first spot   : {back * 1000:6.1f} mm, {angle:.2f} deg')
        self.say(f'Largest tilt during the mission: {math.degrees(self.max_tilt):6.2f} deg')
        self.say(f'Object put down on its stand   : {"yes" if delivered else "NO"}, '
                 f'{placed * 1000:.1f} mm from the centre')
        ok = delivered and arrival < 0.03 and back < 0.05 and angle < 3.0
        self.say('MISSION SUCCEEDED' if ok else 'MISSION FINISHED, BUT A CHECK FAILED')
        return ok


def main():
    rclpy.init()
    node, ok = Mission(), False
    try:
        ok = node.run()
    except MissionError as error:
        node.get_logger().error(f'MISSION STOPPED: {error}')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.cmd.publish(Twist())
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
