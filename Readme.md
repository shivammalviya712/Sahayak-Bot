# Sahayak-Bot 🤖

A ROS-based mobile-manipulation project that combines **navigation**, **manipulation**, and **3D perception** in Gazebo.

Sahayak-Bot integrates:
- a simulated **eBot mobile base**,
- a **UR5 manipulator** with gripper and MoveIt planning,
- and **point-cloud object recognition/localization** pipelines using PCL.

## 🎬 Demo

**Watch the demo video:**
https://youtu.be/FvcT-g8mvYQ?si=PBTunWmAGkuqvrT6

---

## Table of Contents

- [Project Overview](#project-overview)
- [Repository Layout](#repository-layout)
- [Core Capabilities](#core-capabilities)
- [Prerequisites](#prerequisites)
- [Build](#build)
- [Run](#run)
- [Task Launches](#task-launches)
- [Perception Pipeline Notes](#perception-pipeline-notes)
- [Troubleshooting](#troubleshooting)
- [Contributing](#contributing)

---

## Project Overview

This repository is organized as a catkin workspace package set for simulation-first robotics development.
It is aimed at end-to-end workflows such as:

1. spawning robot + scene in Gazebo,
2. planning and executing manipulator actions in MoveIt,
3. processing depth/point-cloud streams for object understanding,
4. running scenario-based tasks (`task1` to `task4`).

---

## Repository Layout

- `ebot_description/`
  URDF/Xacro models, Gazebo launch files, meshes, and planning-scene assets.

- `ebot_mani/`
  MoveIt configuration, launch files, controllers, and Python helper scripts.

- `object_recognition/`
  PCL-based recognition stack (filters, camera interface, correspondence grouping, localization).

- `lab/`
  Additional C++ experimentation code for recognition/manipulation.

- `Trash/`
  Archived artifacts, intermediate point-cloud files, and historical debug data.

---

## Core Capabilities

- Gazebo simulation with robot/world task launches.
- MoveIt planning pipeline for arm + gripper workflows.
- Point-cloud filtering flow including voxel, passthrough, RANSAC, and clustering stages.
- 3D object recognition/localization with reusable model point clouds.
- Scenario launch support through `task1.launch` ... `task4.launch`.

---

## Prerequisites

Typical known-good stack (adjust for your environment):

- Ubuntu + ROS 1 (Melodic-era setup recommended)
- Catkin build tools (`catkin_make` or `catkin build`)
- Gazebo with `gazebo_ros`
- MoveIt
- PCL + ROS bridges (`pcl_ros`, `pcl_conversions`)

> Dependency versions can vary based on your ROS distro and local simulator configuration.

---

## Build

From catkin workspace root:

```bash
catkin_make
source devel/setup.bash
```

If you use `catkin build`, keep package dependencies sourced accordingly.

---

## Run

### Start a task scene

```bash
roslaunch ebot_description task1.launch
roslaunch ebot_description task2.launch
roslaunch ebot_description task3.launch
roslaunch ebot_description task4.launch
```

### Start manipulation stack

```bash
roslaunch ebot_mani my_launch.launch
```

### Run object recognition

Use relevant nodes/scripts under:
- `object_recognition/src/` (C++ nodes)
- `object_recognition/scripts/` (Python utilities)

---

## Task Launches

- `task1.launch`: base eBot in task1 world.
- `task2.launch`: eBot in office/lab-like navigation world.
- `task3.launch`: UR5 packaging scene with optional rosbag hooks.
- `task4.launch`: lab packaging scene + manipulator launch + optional recording.

---

## Perception Pipeline Notes

The repository includes building blocks commonly used in point-cloud perception:

- downsampling (voxel grid),
- region filtering (passthrough/crop-box style),
- dominant plane removal (RANSAC),
- clustering (object candidate separation),
- model matching and correspondence grouping.

This enables object-level localization in simulation workflows and lab-style experiments.

---

## Troubleshooting

- **Gazebo appears slow at startup**: wait for world/model initialization to complete.
- **TF / frame issues in RViz**: verify `joint_state_publisher` + `robot_state_publisher` and check frame names in launch/config.
- **Octomap/perception performance**: reduce sensor update rates, point cloud density, or processing frequency.
- **MoveIt group errors**: ensure URDF/SRDF and kinematics config are aligned for manipulator and gripper groups.

---

## Contributing

1. Create a focused branch.
2. Document reproducible run steps for your change.
3. Validate launch behavior in your ROS/Gazebo setup.
4. Open a PR with expected vs actual behavior and logs/screenshots where relevant.

---

## Acknowledgements

Built on top of the ROS, Gazebo, MoveIt, and PCL ecosystems.
