"""Geometry checks on the real model: does the arm fit under the wings, and does nothing touch?"""
import math
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial import cKDTree

SRC = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC / 'velora_mission' / 'scripts'))
sys.path.insert(0, str(SRC / 'velora_description' / 'test'))
import arm_kinematics as arm                                         # noqa: E402
from test_robot_description import link_poses, transform, vec, XACRO  # noqa: E402

DISTANCE, HEIGHT = 2.29 - (2.0 + arm.ARM_X), 0.20                    # as in mission.yaml
CUBE = 0.04
ARM_LINKS = ('turret', 'upper_arm', 'forearm', 'gripper', 'left_finger', 'right_finger')


def joints(pose, wings=0.0, fingers=0.0):
    q = dict(zip(('arm_yaw_joint', 'arm_shoulder_joint', 'arm_elbow_joint'), pose))
    return {**q, 'left_wing_joint': wings, 'right_wing_joint': wings,
            'left_finger_joint': fingers, 'right_finger_joint': fingers}


def surface(geometry, step=0.004):
    """Points spread over the surface of a visual shape."""
    shape = geometry[0]
    if shape.tag == 'mesh':
        v, f = [], []
        for row in Path(shape.get('filename')[7:]).read_text().splitlines():
            if row.startswith('v '):
                v.append(row.split()[1:])
            elif row.startswith('f '):
                f.append([int(c.split('/')[0]) - 1 for c in row.split()[1:]])
        v, f = np.array(v, float), np.array(f)
        t = v[f]
        area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1) / 2
        rng = np.random.default_rng(0)
        pick = rng.choice(len(t), int(area.sum() / step**2 * 3), p=area / area.sum())
        a, b = rng.random((2, len(pick), 1))
        a, b = np.where(a + b > 1, 1 - a, a), np.where(a + b > 1, 1 - b, b)
        t = t[pick]
        return t[:, 0] + a * (t[:, 1] - t[:, 0]) + b * (t[:, 2] - t[:, 0])
    if shape.tag == 'box':
        size = vec(shape.get('size'))
        axes = [np.linspace(-s / 2, s / 2, max(2, int(s / step) + 1)) for s in size]
        p = np.stack(np.meshgrid(*axes, indexing='ij'), -1).reshape(-1, 3)
        return p[(np.abs(np.abs(p) - size / 2) < 1e-9).any(1)]
    r = float(shape.get('radius'))
    if shape.tag == 'sphere':
        return r * np.random.default_rng(0).normal(size=(600, 3)) / 1.0
    h, a = float(shape.get('length')), np.linspace(0, 2 * np.pi, max(12, int(6.3 * r / step)))
    side = [[q * r * np.cos(a), q * r * np.sin(a), np.full_like(a, z)]
            for z in np.linspace(-h / 2, h / 2, int(h / step) + 2) for q in (1,)]
    caps = [[q * r * np.cos(a), q * r * np.sin(a), np.full_like(a, z)]
            for z in (-h / 2, h / 2) for q in np.linspace(0, 1, int(r / step) + 2)]
    return np.concatenate([np.array(x).T for x in side + caps])


@pytest.fixture(scope='module')
def model():
    robot = ET.fromstring(subprocess.check_output(['xacro', str(XACRO)], text=True))
    clouds = {}
    for link in robot.findall('link'):
        parts = [(transform(v.find('origin')), surface(v.find('geometry')))
                 for v in link.findall('visual')]
        if parts:
            clouds[link.get('name')] = np.concatenate([p @ t[:3, :3].T + t[:3, 3] for t, p in parts])
    return robot, clouds


def placed(model, q, prefixes, carry=False):
    robot, clouds = model
    poses = link_poses(robot, q)
    out = [clouds[n] @ poses[n][:3, :3].T + poses[n][:3, 3]
           for n in clouds if n.startswith(tuple(prefixes))]
    if carry:
        g = np.linspace(-CUBE / 2, CUBE / 2, 9)
        cube = np.stack(np.meshgrid(g, g, g), -1).reshape(-1, 3)
        t = poses['tool_link']
        out.append(cube @ t[:3, :3].T + t[:3, 3])
    return np.concatenate(out)


def gap(a, b):
    return cKDTree(a).query(b)[0].min()


def test_lengths_match_the_robot_model(model):
    robot, _ = model
    for pose in ((0, 0, 0), arm.FOLDED, arm.RAISED, (0.3, 0.7, 1.1)):
        tool = link_poses(robot, joints(pose))['tool_link'][:3, 3]
        forward, height = arm.forward_kinematics(*pose)
        expected = [arm.ARM_X + forward * math.cos(pose[0]), forward * math.sin(pose[0]), height]
        assert tool == pytest.approx(expected, abs=1e-6)


def test_inverse_kinematics_reaches_the_point():
    for d, h in ((DISTANCE, HEIGHT), (0.30, 0.25), (0.20, 0.30)):
        assert arm.forward_kinematics(*arm.inverse(d, h)) == pytest.approx((d, h), abs=1e-9)
    with pytest.raises(ValueError):
        arm.inverse(0.6, 0.2)


@pytest.mark.parametrize('carry', [False, True])
def test_folded_arm_fits_under_closed_wings(model, carry):
    fingers = 0.015 if carry else 0.0
    p = placed(model, joints(arm.FOLDED, 0.0, fingers), ARM_LINKS, carry)
    # wing inner surface, same formula as make_meshes.py
    xc, a, b, h, n, wall = -0.125, 0.205, 0.135, 0.135, 2.4, 0.004
    above = p[p[:, 2] > 0.115]
    level = (np.abs((above[:, 0] - xc) / (a - wall))**n + np.abs(above[:, 1] / (b - wall))**n
             + ((above[:, 2] - 0.115) / (h - wall))**n)
    space = gap(placed(model, joints(arm.FOLDED), ('left_wing', 'right_wing')), p)
    print(f'inside level {level.max():.2f} (<1), closest wing point {space * 1000:.1f} mm, '
          f'front {p[:, 0].max():.3f} m')
    assert level.max() < 1.0 and space > 0.004 and p[:, 0].max() < 0.045


def test_wings_open_without_touching(model):
    fixed = placed(model, joints(arm.FOLDED), ('base_link', 'left_wheel', 'right_wheel'))
    # the first millimetres next to the hinge and the rim always start in contact
    inner = placed(model, joints(arm.FOLDED), ARM_LINKS)
    fenders = fixed[np.abs(fixed[:, 1]) > 0.140]
    result = []
    for w in np.linspace(0, arm.WING_OPEN, 13):
        wings = placed(model, joints(arm.FOLDED, w), ('left_wing', 'right_wing'))
        result.append((gap(inner, wings), gap(fenders, wings), wings[:, 2].min()))
    r = np.array(result)
    print(f'arm {r[:, 0].min() * 1000:.1f} mm, wheels and fenders {r[:, 1].min() * 1000:.1f} mm, '
          f'lowest wing point {r[:, 2].min() * 1000:.0f} mm above ground')
    assert r[:, 0].min() > 0.004 and r[:, 1].min() > 0.004


def test_arm_moves_without_touching(model):
    """Follow the whole pick-up path with the wings open."""
    near, around = arm.reach_waypoints(DISTANCE, HEIGHT, 0.0)
    lift = arm.lift_waypoints(DISTANCE, HEIGHT, 0.0)
    body = np.concatenate([placed(model, joints(arm.FOLDED), ('base_link',)),
                           placed(model, joints(arm.FOLDED, arm.WING_OPEN), ('left_wing', 'right_wing'))])
    moving = ('upper_arm', 'forearm', 'gripper', 'left_finger', 'right_finger')
    out = [arm.FOLDED, arm.RAISED, *near, *around]
    back = [around[-1], *lift, arm.RAISED, arm.FOLDED]
    for name, path, fingers, carry in (('out', out, 0.0, False), ('back', back, 0.015, True)):
        worst, where = 1.0, None
        for i, (p, q) in enumerate(zip(path[:-1], path[1:])):
            for s in np.linspace(0, 1, 9):
                pose = tuple(np.array(p) + s * (np.array(q) - np.array(p)))
                g = gap(body, placed(model, joints(pose, arm.WING_OPEN, fingers), moving, carry))
                if g < worst:
                    worst, where = g, (i, round(float(s), 2))
        print(f'{name}: closest approach {worst * 1000:.1f} mm at step {where}')
        assert worst > 0.004
