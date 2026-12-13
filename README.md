# PuzzleBot RGB-D SLAM

End-to-end **offline RGB-D SLAM** on a PuzzleBot mobile robot: Intel RealSense D435i capture on Jetson Nano, conversion to ROS 2 bags, and RTAB-Map mapping in Docker (ROS 2 Humble).

An earlier **monocular visual odometry** coursework baseline is kept under [`baseline/`](baseline/).

## Highlights

- Robot-mounted and handheld D435i capture on Jetson Nano 2GB
- Viewer / SDK `.db3` → ROS 2 bag (depth aligned to colour)
- Offline RTAB-Map in a reproducible Docker image
- Loop-closure map: **424×240 @ 15 FPS**, 202 s, **70 linked poses**, path **5.14 m**, closure between t = 183 s and t = 21 s

## Results

On-robot loop (424×240, ~202 s). One pose graph. Green is the start, the open circle is the end (~5 cm apart), and the short red link is the loop closure.

![Top-down trajectory](rgbd_slam/docs/loop_trajectory.png)

Loop closure: node 183 (t = 183 s) matched to node 21 (t = 21 s).

![Loop-closure matches](rgbd_slam/docs/loop_closure_match.jpg)

Assembled cloud from the 70 linked nodes. The floor and walls meet in a single surface.

![Assembled cloud](rgbd_slam/docs/loop_cloud.jpg)

Occupancy grid from the same map, 5 cm cells. White is free, black is occupied, gray is unknown.

![Occupancy grid](rgbd_slam/docs/loop_grid.png)

## Unity viewer

The 70 linked poses are replayed in 3D in [vision-unity-showcase](https://github.com/Richer211/vision-unity-showcase) (`PuzzleBotTrajectory` scene): orbit, top-down and chase cameras, with the loop closure from node 183 to node 21.

![PuzzleBot trajectory in Unity](https://raw.githubusercontent.com/Richer211/vision-unity-showcase/main/docs/media/puzzlebot_trajectory.gif)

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
