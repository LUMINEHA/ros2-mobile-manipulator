# Simplified mobile manipulator: differential-drive robot with an arm (ROS 2)

A small mobile manipulator: a differential-drive base that carries a 2 to 3 degree-of-freedom arm,
designed, controlled and evaluated in simulation.

> **Status: project starting.** This page describes the robot and the work planned.
> Code, models and results will be added as each step is completed.

## Robot description

| Subsystem | Description |
|---|---|
| Mobile base | Differential drive: two independently driven wheels and a passive caster |
| Arm | 2 to 3 degrees of freedom, mounted on the base |
| Model | A single URDF describing base and arm together |
| Control | One `controller_manager` running both the base controller and the arm controller |

## Objectives

1. **Design** the base and arm as one URDF model and check the position of the centre of gravity.
2. **Actuate** both with `ros2_control`: `diff_drive_controller` for the wheels and a
   joint trajectory controller for the arm, under the same controller manager.
3. **Sequence the task** with a ROS 2 node: drive to a target point, extend the arm, return to the start.
4. **Measure** the stability of the robot (no tipping) for different arm poses, and the arrival error.

## Planned architecture

```mermaid
flowchart LR
    SEQ[Sequencer node] -- velocity commands --> DD[diff_drive_controller]
    SEQ -- arm trajectory --> JTC[joint_trajectory_controller]
    subgraph CM[controller_manager]
        DD
        JTC
    end
    DD --> SIM[Simulated robot]
    JTC --> SIM
    SIM -- odometry and joint states --> SEQ
```

## Task sequence

```mermaid
flowchart LR
    A[Start] --> B[Drive to target] --> C[Extend the arm] --> D[Fold the arm] --> E[Return to start]
```

## How it will be evaluated

| Measurement | Method | Result |
|---|---|---|
| Static stability | Project the centre of gravity of the whole robot onto the ground: it must stay inside the support polygon (wheels and caster) for each arm pose | Not measured yet |
| Dynamic stability | Record base roll and pitch while driving, braking and extending the arm | Not measured yet |
| Arrival error | Distance between the target point and the reached position, over repeated runs | Not measured yet |

## Roadmap

- [ ] URDF model of the base and arm
- [ ] Centre of gravity and stability check
- [ ] Simulation in Gazebo
- [ ] `ros2_control` setup with both controllers
- [ ] Sequencer node: go, reach, return
- [ ] Measurement campaign and results

## Tools

ROS 2 Humble · URDF · `ros2_control` · Gazebo · RViz2
