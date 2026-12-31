#!/usr/bin/env python3
"""VELORA's weight and balance, calculated from the URDF.

The robot stands on three points: the two wheels and the caster. It stays up while its centre of
gravity is above the triangle they form. The MARGIN is the distance from the centre of gravity to
the nearest side of that triangle: 0 means the robot starts to tip.
"""
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np

GRAVITY = 9.81
OBJECT_MASS = 0.1                              # the acorn, kg
FOLDED = {'arm_yaw_joint': 0.0, 'arm_shoulder_joint': -np.pi / 2, 'arm_elbow_joint': np.pi}
WINGS_OPEN = {'left_wing_joint': 1.6, 'right_wing_joint': 1.6}
SUPPORT = ('left_wheel_link', 'caster_link', 'right_wheel_link')      # counter-clockwise from above


def stretched(yaw):
    """Arm straight and level (its longest reach) in the direction `yaw`, wings open."""
    return {**WINGS_OPEN, 'arm_yaw_joint': yaw, 'arm_shoulder_joint': np.pi / 2, 'arm_elbow_joint': 0.0}


def numbers(element, name, default='0 0 0'):
    text = default if element is None else element.get(name, default)
    return np.array([float(v) for v in text.split()])


def rotation(axis, angle):
    """Rodrigues' formula: turn by `angle` around `axis`."""
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def placement(origin):
    t = np.eye(4)
    r, p, y = numbers(origin, 'rpy')
    t[:3, :3] = rotation((0, 0, 1), y) @ rotation((0, 1, 0), p) @ rotation((1, 0, 0), r)
    t[:3, 3] = numbers(origin, 'xyz')
    return t


class RobotModel:

    def __init__(self):
        path = get_package_share_directory('velora_description') + '/urdf/velora.urdf.xacro'
        self.urdf = subprocess.check_output(['xacro', path], text=True)
        root = ET.fromstring(self.urdf)
        self.masses = {}
        for link in root.findall('link'):
            inertial = link.find('inertial')
            if inertial is not None:
                self.masses[link.get('name')] = (float(inertial.find('mass').get('value')),
                                                 placement(inertial.find('origin'))[:3, 3])
        # joints sorted so that a parent always comes before its children
        waiting, known, self.joints = root.findall('joint'), {'base_footprint'}, []
        while waiting:
            ready = [j for j in waiting if j.find('parent').get('link') in known]
            if not ready:
                raise ValueError('the joints do not form a single tree')
            for j in ready:
                known.add(j.find('child').get('link'))
                self.joints.append((j.get('name'), j.get('type'), j.find('parent').get('link'),
                                    j.find('child').get('link'), placement(j.find('origin')),
                                    numbers(j.find('axis'), 'xyz')))
                waiting.remove(j)

    @staticmethod
    def motion(kind, axis, value):
        t = np.eye(4)
        if kind == 'prismatic':
            t[:3, 3] = axis * value
        elif kind != 'fixed' and value:
            t[:3, :3] = rotation(axis, value)
        return t

    def link_poses(self, q):
        """Position of every link, seen from the point on the floor between the wheels."""
        poses = {'base_footprint': np.eye(4)}
        for name, kind, parent, child, origin, axis in self.joints:
            poses[child] = poses[parent] @ origin @ self.motion(kind, axis, q.get(name, 0.0))
        return poses

    def balance(self, q, load=0.0):
        """Centre of gravity (x, y, z), support triangle and gripper position. load: kg held."""
        poses = self.link_poses(q)
        tool = poses['tool_link'][:3, 3]
        total, moment = load, load * tool
        for link, (mass, centre) in self.masses.items():
            total += mass
            moment = moment + mass * (poses[link] @ np.append(centre, 1))[:3]
        return moment / total, np.array([poses[n][:2, 3] for n in SUPPORT]), tool

    def margin(self, q, load=0.0, acceleration=(0.0, 0.0)):
        """Distance to tipping in metres.

        When the robot accelerates, its weight seems to lean backwards: the point to check moves by
        height x acceleration / gravity (the "zero moment point").
        """
        centre, triangle, _ = self.balance(q, load)
        point = centre[:2] - centre[2] / GRAVITY * np.asarray(acceleration)
        return triangle_margin(point, triangle)

    def tipping_load(self, q):
        """Mass in the gripper (kg) that brings the margin to 0."""
        low, high = 0.0, 100.0
        if self.margin(q, high) > 0:
            return float('inf')
        while high - low > 1e-4:
            middle = (low + high) / 2
            low, high = (middle, high) if self.margin(q, middle) > 0 else (low, middle)
        return low


def triangle_margin(point, corners):
    """Distance from a point to the nearest side; negative outside the triangle."""
    distances = []
    for a, b in zip(corners, np.roll(corners, -1, axis=0)):
        side, d = b - a, point - a
        distances.append((side[0] * d[1] - side[1] * d[0]) / np.hypot(*side))
    return min(distances)
