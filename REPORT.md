# VÉLORA: project report (23 December 2026)

## Result

All eight milestones are done. VÉLORA lives in a forest clearing. It drives to the target, opens its wings, takes an acorn
from a stump, stores it inside and closes its wings. It then puts the acorn in a nest and returns to its first spot.

![The robot taking the acorn](screenshots/13_forest_takes_acorn.png)

## Run it

In an Ubuntu terminal:

```bash
source ~/velora_ws/install/setup.bash
ros2 launch velora_mission mission.launch.py
```

Gazebo opens, the robot waits 15 seconds, then the mission takes about a minute and a half. The terminal shows the 15 steps and
the results. Press `Ctrl+C` to stop. To see it again, run the last line again.

| Other commands | What they do |
|---|---|
| `ros2 launch velora_description display.launch.py` | Robot in RViz, with sliders for every joint |
| `ros2 launch velora_bringup velora.launch.py` | Gazebo and the robot, without the mission |
| `ros2 launch velora_mission mission.launch.py world:=velora_world.sdf` | The mission in the plain test area, without the forest |
| `ros2 run velora_analysis stability_study.py` | Calculates the stability and draws graphs 1 and 2 |
| `ros2 run velora_analysis tipping_test.py` | Checks the calculation in Gazebo, without a window (graph 3) |
| `ros2 launch velora_analysis analysis.launch.py` | The mission, recorded (graphs 4 and 5) |
| `cd ~/velora_ws && colcon test && colcon test-result` | All the automatic checks |

The graphs and tables are saved in `~/velora_results` in Ubuntu. A copy is in `results` here.

`drive_test.py` is only a small wheel test: 1 m, a 90° turn, then stop. It is not the mission.

## What was measured

| Measurement | Result |
|---|---|
| Error on arrival at the target | 1.6 mm |
| Acorn put down in the nest | 2.0 mm from its centre |
| Error back on the first spot | 4.5 mm and 0.25° |
| Largest tilt during the mission | 0.00° |
| Automatic checks | 36 of 36 passed |

These are from the final run. The project was also copied to an empty folder, built there and run once: the mission succeeded. Before the turning calibration (`wheel_separation_multiplier`), the object landed 19.5 mm off.

The errors compare Gazebo's true position with the wanted position. The robot itself only uses its own sensors.

### Stability (total mass 10.98 kg)

The robot tips when its centre of gravity leaves the triangle formed by the two wheels and the caster.

| Position | Distance to tipping, empty | With the 100 g acorn | Load that tips it |
|---|---|---|---|
| Arm folded, wings closed | 80.7 mm | 81.2 mm | never |
| Arm folded, wings open | 84.0 mm | 84.6 mm | never |
| Full stretch to the front | 90.4 mm | 86.4 mm | 2.88 kg |
| Full stretch to the side | 75.6 mm | 72.5 mm | 3.05 kg |
| Full stretch to the back left (the weakest) | 72.2 mm | 68.5 mm | 2.34 kg |
| Full stretch to the back | 76.5 mm | 74.2 mm | 4.85 kg |

"Never" means that the load is inside the triangle, so it cannot tip the robot.

**Checked in Gazebo:** 24 copies of the robot, with loads from 80 % to 120 % of the calculated limit. Gazebo and the
calculation agree in all 24 cases.

![Calculated limit and what happened in Gazebo](results/3_tipping_test.png)

**During the mission:** the distance to tipping never went below 77.8 mm, including acceleration and turning.

![Distance to tipping during the mission](results/4_stability_during_mission.png)

### Clearances

| Check | Smallest distance |
|---|---|
| Folded arm and object, to the closed wings | 21.8 mm |
| Opening wings, to the wheels and wheel covers | 17.3 mm |
| Moving arm, to the body and open wings | 10.6 mm |

## What changed from the picture of the Scarab

- **The arm is lower and folds flat inside the body.** The upper arm sits beside the forearm to make this possible.
- **The lower body is fixed; only the top opens.** Full-height wings hit the wheels. The name also stays readable.
- **The gripper has two fingers that really close**, instead of the three fixed claws in the picture.
- **The robot reverses 25 cm before turning**, because its tail would hit the stump.

## Against the professor's sheet

| Asked | Where it is |
|---|---|
| One URDF, base and arm with 2 or 3 joints | `velora.urdf.xacro`, 3-joint arm (the wings and fingers are extra joints) |
| Centre of gravity check | `robot_model.py`, `stability_study.py` |
| `diff_drive_controller` and trajectory controller in one `controller_manager` | `controllers.yaml` |
| Sequential node: go, extend the arm, return | `mission.py` |
| Stability by arm position, arrival error | `velora_analysis`, tables above |

## Limits to know

- The robot has no camera: the acorn's position is written in `mission.yaml`.
- The wings have no collision shape in Gazebo. The clearance check replaces it.
- The wheels touch the floor on a narrow strip, and the caster is a low-friction ball.
- All masses are estimates, so the tipping loads are too. The arm motors have not been checked for loads near those limits.
- The tipping test uses robots with blocked joints, standing still.
- For contacts, the acorn is a simple cylinder. Far trees, grass, ferns, mushrooms and stones are decoration.

## If something goes wrong

- **Black Gazebo view for a few seconds:** normal while it loads.
- **Jerky picture:** unlock Ubuntu's screen. A locked screen almost stops drawing.
- **`MISSION STOPPED`:** the message says which step failed. Press `Ctrl+C` and start again.
- **You changed a file:** run `cd ~/velora_ws && colcon build`, then the `source` line again.
- **Ubuntu has no network:** run `nmcli device connect ens33` in Ubuntu.

The project is in `velora_ws/src` here, and in `~/velora_ws/src` in Ubuntu. The Ubuntu copy is the one that runs.
