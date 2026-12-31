#!/usr/bin/env python3
"""Does Gazebo agree with the calculation? Heavier and heavier loads until the robot tips.

Copies of the robot stand side by side, each with its arm at full stretch and a load in the
gripper a little below or above the calculated limit. Gazebo then shows which ones fall.

ros2 run velora_analysis tipping_test.py         -> graph and table in ~/velora_results
"""
import csv
import math
import os
import re
import signal
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from charts import BLUE, BURGUNDY, chart, INK, RESULTS, save
import numpy as np
from robot_model import placement, RobotModel, stretched

DIRECTIONS = (('front', 0.0), ('side', np.pi / 2), ('back left', np.radians(123)), ('back', np.radians(174)))
PARTS = (0.80, 0.90, 0.96, 1.04, 1.10, 1.20)   # part of the calculated tipping load
FALLEN = 3.0                                   # degrees


def rigid_copy(robot, q, load):
    """The robot as Gazebo reads it, with its joints blocked in one position and a load added."""
    root = ET.fromstring(robot.urdf)
    for joint in root.findall('joint'):
        if joint.get('type') != 'fixed':
            t = placement(joint.find('origin')) @ robot.motion(
                joint.get('type'), np.array([float(v) for v in joint.find('axis').get('xyz').split()]),
                q.get(joint.get('name'), 0.0))
            r = t[:3, :3]
            rpy = (math.atan2(r[2, 1], r[2, 2]), math.asin(max(-1, min(1, -r[2, 0]))), math.atan2(r[1, 0], r[0, 0]))
            joint.set('type', 'fixed')
            joint.find('origin').set('xyz', ' '.join(f'{v:.9f}' for v in t[:3, 3]))
            joint.find('origin').set('rpy', ' '.join(f'{v:.9f}' for v in rpy))
    for link in root.findall('link'):
        for visual in link.findall('visual'):
            link.remove(visual)
    i = load * 1e-4
    root.append(ET.fromstring(f'<link name="load"><inertial><mass value="{load}"/><inertia ixx="{i}" iyy="{i}" '
                              f'izz="{i}" ixy="0" ixz="0" iyz="0"/></inertial></link>'))
    root.append(ET.fromstring('<joint name="load_joint" type="fixed"><parent link="tool_link"/>'
                              '<child link="load"/></joint>'))
    with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as file:
        file.write(ET.tostring(root, encoding='unicode'))
    try:
        sdf = subprocess.check_output(['ign', 'sdf', '-p', file.name], text=True, stderr=subprocess.DEVNULL)
    finally:
        os.unlink(file.name)
    return re.search(r'<model.*</model>', sdf, re.S).group(0)


def measure_tilts(models):
    """Let all the robots stand in Gazebo for 6 seconds and read how much each one leans."""
    world = ['<sdf version="1.8"><world name="tipping"><physics name="p" type="ignored">'
             '<max_step_size>0.002</max_step_size><real_time_factor>0</real_time_factor></physics>'
             '<plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>'
             '<plugin filename="ignition-gazebo-scene-broadcaster-system" '
             'name="ignition::gazebo::systems::SceneBroadcaster"/>'
             '<model name="floor"><static>true</static><link name="l"><collision name="c"><geometry><plane>'
             '<normal>0 0 1</normal><size>200 200</size></plane></geometry></collision></link></model>']
    for n, model in enumerate(models):
        world.append(re.sub(r"<model name=['\"][^'\"]*['\"]>", f'<model name="robot_{n}"><pose>0 {2 * n} 0.001 0 0 0</pose>',
                            model, count=1))
    with tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False) as file:
        file.write('\n'.join(world) + '</world></sdf>')
    env = dict(os.environ, IGN_PARTITION=f'velora_tipping_{os.getpid()}')     # away from any open Gazebo
    server = subprocess.Popen(['ign', 'gazebo', '-s', '-r', '-v', '1', file.name], env=env, start_new_session=True,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        end = time.time() + 60
        while time.time() < end:
            text = subprocess.run(['timeout', '10', 'ign', 'topic', '-e', '-n', '1', '-t',
                                   '/world/tipping/dynamic_pose/info'], env=env, capture_output=True, text=True).stdout
            seconds = re.search(r'stamp \{\s*sec: (\d+)', text)
            if seconds and int(seconds.group(1)) >= 6:
                break
            time.sleep(0.5)
        else:
            raise RuntimeError('Gazebo did not answer')
    finally:
        os.killpg(server.pid, signal.SIGKILL)
        os.unlink(file.name)
    tilts = {}
    for part in text.split('pose {')[1:]:
        name = re.search(r'name: "robot_(\d+)"', part)
        turn = re.search(r'orientation \{(.*?)\}', part, re.S)
        if name and turn:
            q = dict(re.findall(r'(\w): (\S+)', turn.group(1)))
            x, y = float(q.get('x', 0)), float(q.get('y', 0))
            tilts[int(name.group(1))] = math.degrees(math.acos(max(-1, min(1, 1 - 2 * (x * x + y * y)))))
    return [tilts[n] for n in range(len(models))]


def main():
    robot = RobotModel()
    cases = [(name, yaw, robot.tipping_load(stretched(yaw))) for name, yaw in DIRECTIONS]
    cases = [(name, yaw, limit, part * limit) for name, yaw, limit in cases if math.isfinite(limit) for part in PARTS]
    tilts = measure_tilts([rigid_copy(robot, stretched(yaw), load) for _, yaw, _, load in cases])
    rows = [(name, limit, load, tilt, tilt > FALLEN) for (name, _, limit, load), tilt in zip(cases, tilts)]

    figure, axes = chart('Gazebo tips where the calculation says',
                         'Load in the gripper with the arm at full stretch, robot standing still', (9, 5.2))
    names = list(dict.fromkeys(r[0] for r in rows))
    for i, name in enumerate(names):
        mine = [r for r in rows if r[0] == name]
        axes.plot([mine[0][1]] * 2, [i - .3, i + .3], color=INK, lw=2.5, label='calculated limit' if not i else None)
        axes.annotate(f'{mine[0][1]:.2f} kg', (mine[0][1], i + .3), (0, 4), textcoords='offset points', ha='center')
        for fallen, colour, marker, text in ((False, BLUE, 'o', 'stayed up in Gazebo'),
                                             (True, BURGUNDY, 'X', 'tipped in Gazebo')):
            loads = [r[2] for r in mine if r[4] == fallen]
            axes.plot(loads, [i] * len(loads), marker, ms=10, color=colour, mec='white', mew=1.5,
                      label=text if not i else None)
    axes.set(ylim=(-.6, len(names) + .15), xlabel='Load (kg)')
    axes.set_xlim(left=0)
    axes.set_yticks(range(len(names)), [f'arm to the {n}' for n in names])
    axes.grid(axis='y', visible=False)
    axes.tick_params(axis='y', labelcolor=INK)
    axes.legend(loc='upper left', ncol=3)
    save(figure, '3_tipping_test.png')
    with open(os.path.join(RESULTS, 'tipping_test.csv'), 'w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['arm_direction', 'calculated_limit_kg', 'load_kg', 'tilt_deg', 'tipped'])
        writer.writerows((a, round(b, 3), round(c, 3), round(d, 2), e) for a, b, c, d, e in rows)
    agree = sum(r[4] == (r[2] > r[1]) for r in rows)
    for r in rows:
        end = 'TIPPED' if r[4] else 'stayed up'
        print(f'{r[0]:10} {r[2]:6.2f} kg ({r[2] / r[1]:4.0%} of the limit)  tilt {r[3]:5.1f} deg  {end}')
    print(f'Gazebo and the calculation agree in {agree} of {len(rows)} cases')


if __name__ == '__main__':
    main()
