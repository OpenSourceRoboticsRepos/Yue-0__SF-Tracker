# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

SF-Tracker (IROS 2024): trajectory planning for an omnidirectional robot that follows a moving target. Position and
orientation are planned one after the other: A* + key-point graph + Dijkstra give a reference path, a cubic B-spline is
optimised for safety (ESDF), smoothness and feasibility, and a second B-spline gives the yaw that keeps the target in view.
ROS 1 Noetic catkin workspace (the repository root is the workspace), C++14, OpenCV, Eigen.

## Layout

- `src/sf_tracker/src/costmap.cpp`: `/scan` -> 20 x 20 m robot-centred grid at 1 cm (`/costmap`, `/esdf`), 10 Hz
- `src/sf_tracker/src/planner.cpp`: replans every 0.1 s, publishes `/trajectory` and `/bspline`; both cost functions `f` are here
- `src/sf_tracker/src/control.cpp`: evaluates the derivative of the B-spline at 50 Hz -> `/cmd_vel`
- `src/sf_tracker/include/sf_tracker/{path,trajectory,orientation,control}.hpp`, `include/utils/` (A*, BFS, Dijkstra, B-spline, LBFGS-Lite)
- `src/sf_tracker/launch/planning.launch`: all parameters (Table I of the paper)
- `src/simulator`: Gazebo world of the paper (8 x 4.5 m), robot URDF, `target` node (moves at 1.5 m/s towards `/initialpose`)
- `src/real_world`: robot driver side (lidar merge, RealSense + HiT tracker in ONNX); needs the hardware

The `map` frame is attached to the robot (static transform, robot at (10, 10)), so plans are in the body frame.

## Run (upstream way, ROS Noetic)

```bash
CPATH=/usr/include/eigen3 catkin_make && source devel/setup.bash
roslaunch simulator tracking.launch     # move the target with "2D Pose Estimate" in RViz
```

`sf_tracker/CMakeLists.txt` does not add the Eigen include directory, hence `CPATH`.

## Docker (replication)

```bash
docker build -t osrr/yue-0__sf-tracker:demo .
docker run --rm --cpus=2 --memory=24g osrr/yue-0__sf-tracker:demo                       # 5 trials, ends with [demo] RESULT
docker run --rm -e LEAD=1.5 osrr/yue-0__sf-tracker:demo                                 # target waits for the robot
docker run --rm -e FIXED=1 osrr/yue-0__sf-tracker:demo                                  # with docker/fixes.patch
docker run --rm -e TIMING=1 osrr/yue-0__sf-tracker:demo                                 # computing times (Table III)
```

- `docker/demo.launch`: upstream simulation and planner launch files without RViz.
- `docker/run_demo.py`: drives the upstream target node along `docker/fig5c_target.csv` (red curve of Fig. 5(c), digitised),
  records a bag and CSV files per trial, computes Table II (dangerous share, distance, yaw error) and compares with the paper.
- `docker/arena.py`: box geometry read from `map.world`, clearance, footprint, line of sight, yaw error.
- `docker/timing.patch`, `docker/fixes.patch`: applied to copies of the workspace in the image, never to `src/`.
- The simulated lidar is `gpu_ray`: it needs an OpenGL context, given by Xvfb + Mesa (no GPU needed).
