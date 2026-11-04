# PuzzleBot VO → RGB-D SLAM

Monocular visual odometry baseline for PuzzleBot, plus **Phase 1** offline RGB-D SLAM
with Intel RealSense D435i (Jetson Nano capture → Mac Docker / ROS 2 Humble → RTAB-Map).

> **Repo name:** keep `PuzzleBot-VO` for now. A rename (e.g. to emphasize RGB-D / VIO) can wait until Phase 2 (on-robot + live mapping) lands.

## What’s in this repository

| Path | Role |
|------|------|
| [`Visual_Odometry_PuzzleBot.py`](Visual_Odometry_PuzzleBot.py) | Original monocular VO baseline |
| [`Monocular_Camera_Calibration.py`](Monocular_Camera_Calibration.py) | Calibration helpers |
| [`rgbd_slam/`](rgbd_slam/) | **Phase 1** Docker + scripts + notes for RGB-D offline SLAM |

Details, run commands, and Phase 2 boundary: **[`rgbd_slam/README.md`](rgbd_slam/README.md)**.

## Results (validated)

- Hardware: PuzzleBot + Jetson Nano 2GB + Intel RealSense D435i
- Pipeline: on-robot / handheld `.db3` → ROS 2 bag (depth aligned to colour) → offline RTAB-Map in Docker
- Handheld map example: **44 nodes**; **robot-mounted** drive example: **26 nodes** (~30 s, 640×480@15)

### Robot-mounted SLAM (Nov 2026)

Graph view (occupancy / trajectory) from `rtabmap_20261104_214621.db`:

![RTAB-Map graph view from robot-mounted capture](rgbd_slam/docs/robot_slam_graph.png)

Feature matching between keyframes (visual odometry front-end):

![RTAB-Map feature matches between keyframes](rgbd_slam/docs/robot_slam_features.jpg)

Large bags and `.db` map files are **not** in git (see `.gitignore`). Reproduce locally with the scripts under `rgbd_slam/`.

## Authorship vs third-party

**Implemented in this project (ours):**

- Docker image wiring (`rgbd_slam/docker/`)
- Host/container scripts (`rgbd_slam/scripts/`), including Viewer→ROS 2 conversion and offline RTAB-Map runner
- Config + capture/run notes
- Integration path from the monocular VO baseline to RGB-D offline SLAM

**Used as dependencies (not authored here):**

- [Intel librealsense](https://github.com/IntelRealSense/librealsense) / RealSense Viewer
- [ROS 2 Humble](https://docs.ros.org/en/humble/)
- [`realsense2_camera`](https://github.com/IntelRealSense/realsense-ros), [`rtabmap_ros`](https://github.com/introlab/rtabmap_ros)

## License / course context

Student / portfolio robotics project. Third-party packages keep their own licenses.
