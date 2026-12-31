# VÉLORA: simplified mobile manipulator (ROS 2)

A small mobile manipulator shaped like a scarab: a differential-drive base that carries a 3 degree-of-freedom arm,
designed, controlled and evaluated in simulation.

> **Status: finished.** The robot completes its whole mission in Gazebo, and the results below are measured.

![VÉLORA taking the acorn from the stump](screenshots/13_forest_takes_acorn.png)

VÉLORA drives to a stump in a forest clearing, opens its wings, takes an acorn and stores it inside. It then puts the
acorn in a nest and returns to its first spot.

## Robot description

![VÉLORA in RViz2, wings open and arm out](screenshots/16_rviz_scarab.png)

| Subsystem | Description |
|---|---|
| Mobile base | Differential drive: two independently driven wheels and a passive caster |
| Arm | 3 degrees of freedom (yaw, shoulder, elbow) with a two-finger gripper |
| Wings | Two wings that open to let the arm out |
| Model | A single URDF describing base and arm together, 10.98 kg in total (estimated masses) |
| Control | One `controller_manager` running the base, arm, wing and gripper controllers |

## Environment

The mission takes place in a forest clearing built for Gazebo. The nest is on the left, the robot starts in the ivory
ring, and the acorn waits on the stump by the burgundy ring. A plain test area without the forest is also included
(`world:=velora_world.sdf`).

![The forest clearing at the start of the mission](screenshots/12_forest_start.png)

## Install and run

You need **Ubuntu 22.04** (64-bit Intel/AMD, a virtual machine works), at least 12 GB of free disk space and Internet.

1. On this page, click **Code > Download ZIP** and extract it in Ubuntu.
2. Copy the `velora_ws` and `setup` folders into your Home folder.
3. Install ROS 2 Humble and Gazebo Fortress. This takes a while and is only needed once:

   ```bash
   sudo bash ~/setup/install_velora_env.sh
   ```

4. When `DONE` appears, close the terminal, open a new one and build:

   ```bash
   cd ~/velora_ws && colcon build
   ```

5. Start the mission:

   ```bash
   source ~/velora_ws/install/setup.bash
   ros2 launch velora_mission mission.launch.py
   ```

The mission starts after 15 seconds and takes about a minute and a half. To see only the robot in RViz2, run
`ros2 launch velora_description display.launch.py`.

The same steps are available in French in [ETAPES.txt](ETAPES.txt).

## Architecture

```mermaid
flowchart LR
    SEQ[Mission node] -- velocity commands --> DD[diff_drive_controller]
    SEQ -- trajectories --> JTC[Trajectory controllers: arm, wings, gripper]
    subgraph CM[controller_manager]
        DD
        JTC
    end
    DD --> SIM[Robot in Gazebo]
    JTC --> SIM
    SIM -- odometry and joint states --> SEQ
```

## Task sequence

```mermaid
flowchart LR
    A[Start] --> B[Drive to the stump] --> C[Open the wings, take the acorn] --> D[Fold the arm, close the wings] --> E[Put the acorn in the nest] --> F[Return to start]
```

## Results

Mission values come from the final recorded run and use Gazebo's true positions.

| Measurement | Result |
|---|---|
| Arrival error at the target | 1.6 mm |
| Acorn put down in the nest | 2.0 mm from its centre |
| Error back at the start | 4.5 mm and 0.25° |
| Largest tilt during the mission | 0.00° |
| Smallest distance to tipping while moving | 77.8 mm |

### Static stability

The robot tips when its centre of gravity leaves the triangle formed by the two wheels and the caster.

| Arm position | Distance to tipping, empty | With the 100 g acorn | Load that tips it |
|---|---|---|---|
| Folded, wings closed | 80.7 mm | 81.2 mm | never |
| Folded, wings open | 84.0 mm | 84.6 mm | never |
| Full stretch to the front | 90.4 mm | 86.4 mm | 2.88 kg |
| Full stretch to the side | 75.6 mm | 72.5 mm | 3.05 kg |
| Full stretch to the back left (the weakest) | 72.2 mm | 68.5 mm | 2.34 kg |
| Full stretch to the back | 76.5 mm | 74.2 mm | 4.85 kg |

The calculated limits were checked in Gazebo with 24 loaded robots: calculation and simulation agree in all 24 cases.

![Calculated tipping limit compared with Gazebo](results/3_tipping_test.png)

### Limits

- The robot has no camera: the acorn's position is written in `mission.yaml`.
- The masses are estimates, so the tipping loads are too.
- Everything was measured in simulation, not on a real robot.

## Repository contents

| Path | Contents |
|---|---|
| `velora_ws/src` | The six ROS 2 packages: description, Gazebo world, control, bringup, mission and analysis |
| `setup` | Installation scripts for Ubuntu 22.04 |
| `results`, `screenshots` | Graphs, tables and pictures |
| `doc` | Design and environment proposals |
| [REPORT.md](REPORT.md), [RAPPORT.md](RAPPORT.md) | Full report, in English and in French |
| `*.pdf` | Project guides, student guide and practical work (TP) |

## Tools

ROS 2 Humble · URDF · `ros2_control` · Gazebo Fortress · RViz2
