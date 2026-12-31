"""Checks on the stability calculation, and the smallest margins we accept."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from robot_model import FOLDED, OBJECT_MASS, RobotModel, stretched, triangle_margin  # noqa: E402

TRIANGLE = np.array([[0, 1.0], [-1, 0], [0, -1]])


@pytest.fixture(scope='module')
def robot():
    return RobotModel()


def test_margin_of_a_simple_triangle():
    assert triangle_margin(np.array([-0.2, 0]), TRIANGLE) == pytest.approx(0.2)
    assert triangle_margin(np.array([0.1, 0]), TRIANGLE) == pytest.approx(-0.1)


def test_acceleration_moves_the_weight(robot):
    # Speeding up leans the weight towards the single caster, where the triangle is narrow
    assert robot.margin(FOLDED, acceleration=(0.6, 0)) < robot.margin(FOLDED)
    # Extremely hard braking would tip the robot over its wheels
    assert robot.margin(FOLDED, acceleration=(-15, 0)) < 0


def test_tipping_load_is_where_the_margin_is_zero(robot):
    pose = stretched(np.pi / 2)
    assert robot.margin(pose, robot.tipping_load(pose)) == pytest.approx(0, abs=1e-4)


@pytest.mark.parametrize('degrees', range(-170, 171, 20))
def test_stable_with_the_acorn_in_every_direction(robot, degrees):
    assert robot.margin(stretched(np.radians(degrees)), OBJECT_MASS) > 0.05
