#!/usr/bin/env python3
"""Records a whole mission, then draws its stability and its position error.

ros2 launch velora_analysis analysis.launch.py   -> mission + graphs in ~/velora_results
"""
import csv
import math
import os
import re

from charts import BLUE, BURGUNDY, chart, INK, IVORY, MUTED, RESULTS, save
from nav_msgs.msg import Odometry
import numpy as np
from rcl_interfaces.msg import Log
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from robot_model import OBJECT_MASS, RobotModel
from sensor_msgs.msg import JointState

PERIOD = 0.05                                  # one measurement every 0.05 s of simulated time
COLUMNS = ['time_s', 'step', 'true_x', 'true_y', 'true_heading', 'odom_x', 'odom_y', 'tilt_deg', 'speed',
           'turn_speed', 'carrying']
PHASES = ((1, 'drive'), (4, 'take the acorn'), (9, 'turn and drive back'), (11, 'put it down'), (14, 'go home'))


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)),
            math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x**2 + q.y**2))))))


class Recorder(Node):

    def __init__(self):
        super().__init__('mission_recorder',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.truth = self.odom = self.verdict = None
        self.joints, self.rows, self.results, self.step, self.last = {}, [], [], 0, -1.0
        self.odom_log = []
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Log, '/rosout', self.on_log, 50)

    def on_odom(self, msg):
        self.odom = pose(msg)
        self.odom_log.append((stamp(msg), *self.odom[:2]))

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def on_log(self, msg):
        if msg.name != 'mission':
            return
        step = re.match(r'(\d+)/15', msg.msg)
        if step:
            self.step = int(step.group(1))
        elif msg.msg.startswith('MISSION'):
            self.verdict = msg.msg
        elif self.step == 15:
            self.results.append(msg.msg)

    def on_truth(self, msg):
        time = stamp(msg)
        self.truth = pose(msg)
        if self.step == 0 or self.odom is None or len(self.joints) < 9 or time - self.last < PERIOD - 1e-6:
            return
        self.last = time
        gap = 0.070 - self.joints['left_finger_joint'] - self.joints['right_finger_joint']
        x, y, heading, tilt = self.truth
        self.rows.append(([time, self.step, x, y, heading, self.odom[0], self.odom[1], tilt, msg.twist.twist.linear.x,
                           msg.twist.twist.angular.z, int(gap < 0.045)], dict(self.joints)))


def smooth(values, width=5):
    padded = np.pad(values, width // 2, mode='edge')
    return np.convolve(padded, np.ones(width) / width, mode='valid')


def shade_phases(axes, time, step, top):
    """Name the parts of the mission above the graph."""
    starts = [time[np.argmax(step >= first)] for first, _ in PHASES] + [time[-1]]
    for i, ((_, name), a, b) in enumerate(zip(PHASES, starts, starts[1:])):
        if i % 2:
            axes.axvspan(a, b, color=IVORY, zorder=0, lw=0)
        axes.text((a + b) / 2, top, name, ha='center', va='top', color=MUTED, fontsize=10)


def report(recorder):
    data = np.array([r[0] for r in recorder.rows])
    column = {name: data[:, i] for i, name in enumerate(COLUMNS)}
    time, step, robot = column['time_s'] - column['time_s'][0], column['step'], RobotModel()

    # Acceleration of the centre of gravity: speeding up leans the weight backwards, turning leans it outwards
    speed, turn = smooth(column['speed']), smooth(column['turn_speed'])
    push, twist = smooth(np.gradient(speed, time)), smooth(np.gradient(turn, time))
    still, moving = [], []
    for (row, joints), v, w, a, t in zip(recorder.rows, speed, turn, push, twist):
        load = OBJECT_MASS * row[-1]
        (x, y, _), _, _ = robot.balance(joints, load)
        still.append(1000 * robot.margin(joints, load))
        moving.append(1000 * robot.margin(joints, load, (a - t * y - w * w * x, v * w + t * x - w * w * y)))
    # How far the robot is from where it believes it is. The two positions are not sent at the same
    # moment, so the odometry is first read at the time of each true position
    log = np.array(recorder.odom_log)
    for name, i in (('odom_x', 1), ('odom_y', 2)):
        column[name][:] = np.interp(column['time_s'], log[:, 0], log[:, i])
    error = 1000 * np.hypot(column['true_x'] - column['odom_x'], column['true_y'] - column['odom_y'])

    figure, axes = chart('The robot never comes close to tipping',
                         'Distance to tipping during the mission, from the real joint positions')
    axes.plot(time, moving, color=BLUE, lw=1.6, label='with acceleration and turning')
    axes.plot(time, still, color=BURGUNDY, label='weight only')
    low = int(np.argmin(moving))
    axes.plot(time[low], moving[low], 'o', ms=8, color=BLUE, mec='white', mew=2)
    axes.annotate(f'smallest: {moving[low]:.0f} mm', (time[low], moving[low]), (10, -6), textcoords='offset points',
                  color=INK, va='top')
    axes.axhline(0, color=INK, lw=1.2)
    axes.text(time[-1], 2, 'tips below this line', color=MUTED, ha='right', va='bottom')
    axes.set(xlim=(0, time[-1]), ylim=(-4, 122), xlabel='Time (s)', ylabel='Distance to tipping (mm)')
    shade_phases(axes, time, step, 120)
    axes.legend(loc='lower left', bbox_to_anchor=(0, .06), ncol=2)
    axes.grid(axis='x', visible=False)
    save(figure, '4_stability_during_mission.png')

    figure, axes = chart('Turning causes most of the position error',
                         'Distance between where the robot thinks it is and where it really is')
    axes.plot(time, error, color=BURGUNDY)
    top = max(6.0, 1.35 * error.max())
    axes.annotate(f'{error[-1]:.1f} mm at the end', (time[-1], error[-1]), (-6, 10), textcoords='offset points',
                  ha='right', color=INK)
    axes.set(xlim=(0, time[-1]), ylim=(0, top), xlabel='Time (s)', ylabel='Position error (mm)')
    shade_phases(axes, time, step, top * .985)
    axes.grid(axis='x', visible=False)
    save(figure, '5_position_error.png')

    with open(os.path.join(RESULTS, 'mission.csv'), 'w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(COLUMNS + ['margin_still_mm', 'margin_moving_mm', 'position_error_mm'])
        writer.writerows([round(float(v), 5) for v in (*row, a, b, c)]
                         for row, a, b, c in zip(data, still, moving, error))
    text = recorder.results + [
        f'Smallest distance to tipping, weight only: {min(still):.1f} mm',
        f'Smallest distance to tipping, moving     : {min(moving):.1f} mm',
        f'Largest tilt recorded                    : {column["tilt_deg"].max():.2f} deg', recorder.verdict]
    with open(os.path.join(RESULTS, 'mission_summary.txt'), 'w') as file:
        file.write('\n'.join(text) + '\n')
    print('\n'.join(text))


def main():
    rclpy.init()
    recorder = Recorder()
    try:
        while recorder.verdict is None:
            rclpy.spin_once(recorder, timeout_sec=0.2)
        if len(recorder.rows) > 20 and recorder.step == 15:
            report(recorder)
        else:
            print(f'No graphs: {recorder.verdict}')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
