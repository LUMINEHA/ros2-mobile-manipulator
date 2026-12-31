#!/usr/bin/env python3
"""Stability for every direction of the arm, calculated from the URDF (Gazebo is not needed).

ros2 run velora_analysis stability_study.py      -> graphs and table in ~/velora_results
"""
import csv
import os
import sys

from ament_index_python.packages import get_package_prefix
from charts import BLUE, BURGUNDY, chart, GRID, INK, IVORY, MUTED, RESULTS, save, SHADES
import numpy as np
from robot_model import FOLDED, OBJECT_MASS, RobotModel, stretched, WINGS_OPEN

sys.path.append(os.path.join(get_package_prefix('velora_mission'), 'lib', 'velora_mission'))
from arm_kinematics import inverse  # noqa: E402

YAWS = np.radians(np.arange(-174, 175, 3))     # the yaw joint stops at 175 degrees


def reaching(distance, yaw, height=0.20):
    """Arm holding the object `distance` metres from its yaw axis, at the height of the stumps."""
    _, shoulder, elbow = inverse(distance, height)
    return {**WINGS_OPEN, 'arm_yaw_joint': yaw, 'arm_shoulder_joint': shoulder, 'arm_elbow_joint': elbow}


def draw_directions(robot):
    figure, axes = chart('The robot stays stable in every arm direction',
                         f'Distance to tipping, holding the {OBJECT_MASS * 1000:.0f} g acorn, wings open')
    rows = []
    for reach, colour in zip((0.20, 0.30, 0.40), SHADES):
        margins = [robot.margin(reaching(reach, yaw), OBJECT_MASS) * 1000 for yaw in YAWS]
        rows += [(reach, round(np.degrees(y)), round(m, 2)) for y, m in zip(YAWS, margins)]
        axes.plot(np.degrees(YAWS), margins, color=colour, label=f'{reach * 100:.0f} cm reach')
    worst = min(rows, key=lambda r: r[2])
    axes.plot(worst[1], worst[2], 'o', ms=8, color=SHADES[2], mec='white', mew=2)
    axes.annotate(f'weakest: {worst[2]:.0f} mm', (worst[1], worst[2]), (0, -18), textcoords='offset points',
                  ha='center', color=INK)
    axes.axhline(0, color=INK, lw=1.2)
    axes.text(-178, 2, 'tips below this line', color=MUTED, va='bottom')
    axes.set(xlim=(-180, 180), ylim=(-4, 112), xlabel='Direction of the arm',
             ylabel='Distance to tipping (mm)')
    axes.set_xticks([-180, -90, 0, 90, 180], ['back', 'right', 'front', 'left', 'back'])
    axes.legend(loc='upper left', ncol=3)
    axes.grid(axis='x', visible=False)
    save(figure, '1_stability_by_direction.png')
    with open(os.path.join(RESULTS, 'stability_by_direction.csv'), 'w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['reach_m', 'arm_direction_deg', 'margin_mm'])
        writer.writerows(rows)
    return worst


def draw_centre_of_gravity(robot):
    figure, axes = chart('The centre of gravity stays inside the triangle',
                         f'Seen from above: arm at full stretch with the {OBJECT_MASS * 1000:.0f} g acorn, '
                         'turned all the way round', (9, 6.4))
    _, triangle, _ = robot.balance(FOLDED)
    outline = np.vstack([triangle, triangle[:1]]) * 100
    axes.fill(outline[:, 0], outline[:, 1], color=IVORY, zorder=1)
    axes.plot(outline[:, 0], outline[:, 1], color=MUTED, lw=1.5, zorder=2)
    for (x, y), name, ha, dx in zip(triangle * 100, ('left wheel', 'caster', 'right wheel'),
                                    ('left', 'right', 'left'), (.8, -.8, .8)):
        axes.plot(x, y, 's', ms=10, color=INK, zorder=3)
        axes.text(x + dx, y, name, ha=ha, va='center', color=INK)
    path = np.array([robot.balance(stretched(y), OBJECT_MASS)[0] for y in YAWS]) * 100
    axes.plot(path[:, 0], path[:, 1], color=BURGUNDY, zorder=4, label='arm at full stretch')
    for yaw, name, shift in ((0, 'front', (10, 0)), (np.pi / 2, 'left', (0, 10)), (-np.pi / 2, 'right', (0, -18))):
        c = robot.balance(stretched(yaw), OBJECT_MASS)[0] * 100
        axes.plot(c[0], c[1], 'o', ms=8, color=BURGUNDY, mec='white', mew=2, zorder=5)
        axes.annotate(name, c[:2], shift, textcoords='offset points', color=INK,
                      ha='left' if shift[0] else 'center', zorder=6)
    c = robot.balance(FOLDED, OBJECT_MASS)[0] * 100
    axes.plot(c[0], c[1], 'D', ms=8, color=BLUE, mec='white', mew=2, zorder=5, ls='none',
              label='arm folded, wings closed')
    axes.set(aspect='equal', xlim=(-33, 9), ylim=(-20, 20), xlabel='Back  to  front (cm from the wheel axle)',
             ylabel='Right  to  left (cm)')
    axes.legend(loc='lower left')
    axes.grid(color=GRID)
    save(figure, '2_centre_of_gravity.png')


def main():
    robot = RobotModel()
    worst = draw_directions(robot)
    draw_centre_of_gravity(robot)
    poses = [('Arm folded, wings closed', FOLDED), ('Arm folded, wings open', {**FOLDED, **WINGS_OPEN}),
             ('Full stretch to the front', stretched(0)), ('Full stretch to the side', stretched(np.pi / 2)),
             ('Full stretch to the back left', stretched(np.radians(123))),
             ('Full stretch to the back', stretched(np.radians(174)))]
    lines = ['position,margin_empty_mm,margin_with_acorn_mm,tipping_load_kg']
    print(f'\n{"Position":31}{"empty":>10}{"with acorn":>13}{"tips with":>12}')
    for name, q in poses:
        empty, full, load = (1000 * robot.margin(q), 1000 * robot.margin(q, OBJECT_MASS), robot.tipping_load(q))
        print(f'{name:31}{empty:7.1f} mm{full:10.1f} mm{f"{load:.2f} kg" if np.isfinite(load) else "never":>12}')
        lines.append(f'{name.replace(",", " -")},{empty:.2f},{full:.2f},{load:.3f}')
    with open(os.path.join(RESULTS, 'stability_table.csv'), 'w') as file:
        file.write('\n'.join(lines) + '\n')
    print(f'\nWeakest direction while carrying: {worst[1]} deg, reach {worst[0]} m: {worst[2]:.1f} mm')


if __name__ == '__main__':
    main()
