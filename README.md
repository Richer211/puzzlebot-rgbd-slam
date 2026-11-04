# PuzzleBot RGB-D SLAM

End-to-end **offline RGB-D SLAM** on a PuzzleBot mobile robot: Intel RealSense D435i capture on Jetson Nano, conversion to ROS 2 bags, and RTAB-Map mapping in Docker (ROS 2 Humble).

An earlier **monocular visual odometry** coursework baseline is kept under [`baseline/`](baseline/).

## Highlights

- Robot-mounted and handheld D435i capture on Jetson Nano 2GB
- Viewer / SDK `.db3` → ROS 2 bag (depth aligned to colour)
- Offline RTAB-Map in a reproducible Docker image
- Validated maps: handheld **44 nodes**; on-robot drive **26 nodes** (~30 s @ 640×480 / 15 FPS)

## Results

**Graph / occupancy (on-robot run)**

![RTAB-Map graph view](rgbd_slam/docs/robot_slam_graph.png)

**Keyframe feature matches**

![Feature matches](rgbd_slam/docs/robot_slam_features.jpg)

## Repository layout

| Path | Description |
|------|-------------|
| [`rgbd_slam/`](rgbd_slam/) | Main SLAM pipeline (Docker, scripts, config, figures) |
| [`baseline/`](baseline/) | Monocular VO coursework: calibration, VO, evaluation |
| [`docs/vo/`](docs/vo/) | Monocular VO result plots |

SLAM setup: [`rgbd_slam/README.md`](rgbd_slam/README.md).

## Stack

**Project code:** Docker wiring, record/convert/mapping scripts, configs, notes, baseline VO modules.

**Dependencies:** [librealsense](https://github.com/IntelRealSense/librealsense), [ROS 2 Humble](https://docs.ros.org/en/humble/), [realsense2_camera](https://github.com/IntelRealSense/realsense-ros), [rtabmap_ros](https://github.com/introlab/rtabmap_ros).

Large bag and map database files are gitignored; keep them under `~/puzzlebot_rgbd_slam/` locally.
