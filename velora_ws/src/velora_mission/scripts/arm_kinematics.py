#!/usr/bin/env python3
"""Arm geometry: turns "put the gripper here" into the three joint angles.

The lengths must match velora_description/urdf/properties.xacro (a test checks this).
"""
import math

ARM_X = -0.09                 # yaw axis, measured from the wheel axle
SHOULDER_Z = 0.155            # shoulder height above the ground
UPPER = 0.17                  # shoulder to elbow
LOWER = 0.20 + 0.065          # elbow to the point between the fingertips

FOLDED = (0.0, -math.pi / 2, math.pi)     # yaw, shoulder, elbow: hidden under the wings
RAISED = (0.0, math.radians(-35), math.radians(125))      # out of the body, gripper level
WING_OPEN = 1.6


def inverse(forward, height, yaw=0.0):
    """Joint angles that place the tool `forward` metres from the yaw axis, `height` above ground.

    Law of cosines in the triangle shoulder - elbow - tool, with the elbow kept high.
    """
    up = height - SHOULDER_Z
    reach = math.hypot(forward, up)
    if not abs(LOWER - UPPER) < reach < UPPER + LOWER:
        raise ValueError(f'point at {reach:.3f} m from the shoulder is out of reach '
                         f'({abs(LOWER - UPPER):.3f} to {UPPER + LOWER:.3f} m)')
    inside = math.acos((UPPER**2 + reach**2 - LOWER**2) / (2 * UPPER * reach))
    bend = math.pi - math.acos((UPPER**2 + LOWER**2 - reach**2) / (2 * UPPER * LOWER))
    shoulder = math.atan2(forward, up) - inside
    return yaw, shoulder, bend


def forward_kinematics(yaw, shoulder, elbow):
    """Tool position (distance from the yaw axis, height above ground)."""
    pitch = shoulder + elbow
    return (UPPER * math.sin(shoulder) + LOWER * math.sin(pitch),
            SHOULDER_Z + UPPER * math.cos(shoulder) + LOWER * math.cos(pitch))


def line(start, end, yaw, steps=6):
    """Joint waypoints that move the tool in a straight line between two (forward, height) points."""
    return [inverse(start[0] + (end[0] - start[0]) * k / steps,
                    start[1] + (end[1] - start[1]) * k / steps, yaw) for k in range(1, steps + 1)]


def reach_waypoints(distance, height, yaw):
    """Waypoints from RAISED to just behind the object, then straight around it."""
    before = (distance - 0.07, height + 0.005)
    return [inverse(*before, yaw)], line(before, (distance, height), yaw)


def lift_waypoints(distance, height, yaw):
    """Lift the object off its stand and bring it back above the body."""
    return line((distance, height), (distance - 0.03, height + 0.07), yaw)
