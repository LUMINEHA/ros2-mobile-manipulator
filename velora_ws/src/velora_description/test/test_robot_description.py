"""Checks on the generated URDF: structure, physics and centre of gravity."""
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

XACRO = Path(__file__).resolve().parents[1] / 'urdf' / 'velora.urdf.xacro'

HALF_PI = np.pi / 2
FOLDED = {'arm_shoulder_joint': -HALF_PI, 'arm_elbow_joint': np.pi}
WINGS_OPEN = {**FOLDED, 'left_wing_joint': 1.6, 'right_wing_joint': 1.6}
FORWARD = {**WINGS_OPEN, 'arm_shoulder_joint': HALF_PI, 'arm_elbow_joint': 0.0}
SIDE = {**FORWARD, 'arm_yaw_joint': HALF_PI}
POSES = {'folded': FOLDED, 'wings_open': WINGS_OPEN, 'extended_forward': FORWARD, 'extended_side': SIDE}


def vec(text):
    return np.array([float(v) for v in text.split()])


def rotation(axis, angle):
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def transform(origin):
    t = np.eye(4)
    if origin is not None:
        r, p, y = vec(origin.get('rpy', '0 0 0'))
        t[:3, :3] = rotation((0, 0, 1), y) @ rotation((0, 1, 0), p) @ rotation((1, 0, 0), r)
        t[:3, 3] = vec(origin.get('xyz', '0 0 0'))
    return t


@pytest.fixture(scope='module')
def robot():
    return ET.fromstring(subprocess.check_output(['xacro', str(XACRO)], text=True))


def link_poses(robot, q):
    """Forward kinematics: pose of every link in base_footprint."""
    poses, joints = {'base_footprint': np.eye(4)}, robot.findall('joint')
    while len(poses) <= len(joints):
        before = len(poses)
        for j in joints:
            parent, child = j.find('parent').get('link'), j.find('child').get('link')
            if parent in poses and child not in poses:
                move = np.eye(4)
                if j.get('type') == 'prismatic':
                    move[:3, 3] = vec(j.find('axis').get('xyz')) * q.get(j.get('name'), 0.0)
                elif j.get('type') != 'fixed':
                    move[:3, :3] = rotation(vec(j.find('axis').get('xyz')), q.get(j.get('name'), 0.0))
                poses[child] = poses[parent] @ transform(j.find('origin')) @ move
        assert len(poses) > before, 'the joints do not form a single tree'
    return poses


def centre_of_mass(robot, q):
    poses, total, moment = link_poses(robot, q), 0.0, np.zeros(3)
    for link in robot.findall('link'):
        inertial = link.find('inertial')
        if inertial is not None:
            m = float(inertial.find('mass').get('value'))
            moment += m * (poses[link.get('name')] @ transform(inertial.find('origin')))[:3, 3]
            total += m
    return moment / total, total


def stability_margin(robot, q):
    """Smallest distance from the CoM ground projection to a support-triangle edge (<0: tips)."""
    com, _ = centre_of_mass(robot, q)
    poses = link_poses(robot, q)
    # counter-clockwise seen from above
    corners = [poses[n][:2, 3] for n in ('left_wheel_link', 'caster_link', 'right_wheel_link')]
    margins = []
    for a, b in zip(corners, corners[1:] + corners[:1]):
        e, d = b - a, com[:2] - a
        margins.append((e[0] * d[1] - e[1] * d[0]) / np.linalg.norm(e))
    return min(margins)


def test_single_tree(robot):
    links = {link.get('name') for link in robot.findall('link')}
    children = [j.find('child').get('link') for j in robot.findall('joint')]
    assert links - set(children) == {'base_footprint'}
    assert len(children) == len(set(children))
    assert set(link_poses(robot, {})) == links


def test_expected_joints(robot):
    types = {j.get('name'): j.get('type') for j in robot.findall('joint')}
    assert sorted(n for n, t in types.items() if t == 'continuous') == [
        'left_wheel_joint', 'right_wheel_joint']
    assert sorted(n for n, t in types.items() if t == 'revolute') == [
        'arm_elbow_joint', 'arm_shoulder_joint', 'arm_yaw_joint', 'left_wing_joint',
        'right_wing_joint']
    assert sorted(n for n, t in types.items() if t == 'prismatic') == [
        'left_finger_joint', 'right_finger_joint']


def test_inertias_are_physical(robot):
    for link in robot.findall('link'):
        if link.find('collision') is None:
            continue
        i = link.find('inertial')
        assert i is not None and float(i.find('mass').get('value')) > 0, link.get('name')
        a, b, c = sorted(float(i.find('inertia').get(k)) for k in ('ixx', 'iyy', 'izz'))
        assert a > 0 and a + b >= c * (1 - 1e-9), link.get('name')


def test_wheels_and_caster_touch_ground(robot):
    poses = link_poses(robot, {})
    for name, shape in (('left_wheel_link', 'cylinder'), ('right_wheel_link', 'cylinder'),
                        ('caster_link', 'sphere')):
        link = next(x for x in robot.findall('link') if x.get('name') == name)
        radius = float(link.find(f'collision/geometry/{shape}').get('radius'))
        assert poses[name][2, 3] == pytest.approx(radius, abs=1e-9)


@pytest.mark.parametrize('name', POSES)
def test_statically_stable(robot, name):
    q = POSES[name]
    for joint, angle in q.items():
        limit = robot.find(f"joint[@name='{joint}']/limit")
        assert float(limit.get('lower')) <= angle <= float(limit.get('upper'))
    com, mass = centre_of_mass(robot, q)
    margin = stability_margin(robot, q)
    print(f'{name}: mass={mass:.2f} kg CoM=({com[0]:.4f}, {com[1]:.4f}, {com[2]:.4f}) m '
          f'margin={margin * 1000:.1f} mm')
    assert margin > 0.02


def test_each_link_has_one_inline_colour(robot):
    """RViz2 shows one colour per link, and urdfdom needs the colour written in each visual."""
    for link in robot.findall('link'):
        colours = [v.find('material/color') for v in link.findall('visual')]
        assert None not in colours, link.get('name')
        assert len({c.get('rgba') for c in colours}) <= 1, link.get('name')
