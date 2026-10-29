# Capture / run notes

## Environment (2026-10-23)

- Host: Mac M1 16GB, Docker Desktop 4.42 / Engine 28.2.2
- Image: `puzzlebot-rgbd-slam:humble` (linux/amd64)
- Host librealsense: Homebrew 2.59.1
- Physical D435i: **not connected** during Phase-1 bring-up (USB not visible to Docker; host `rs-enumerate-devices` also empty)

## Smoke pipeline (validated)

- Bag: `bags/smoke_rgbd_20261023_152303` — 320x240 @ 10fps, 90 frames RGB+Depth
- Map DB: `maps/rtabmap_20261023_152318.db` — **9 nodes**
- Trajectory index: `maps/trajectory_20261023_152318.txt`
- Purpose: prove rosbag2 + RTAB-Map offline path on M1 Docker

## Nano Viewer capture (2026-10-27)

- Device: Jetson Nano 2GB + D435i (SN 841612071662), USB3.2
- Recorded with `realsense-viewer` (SDK `.db3`, Motion Module off)
- Source: `bags/nano_20261027/20261027_215608.db3` (~974MB, ~54s, Color+Depth 640x480)
- Converted (align depth→color): `bags/20261027_215608_ros2/`
- Map DB: `maps/rtabmap_20261027_225552.db` — **4 nodes** (pipeline OK; VO lost track after ~4s)
- Trajectory: `maps/trajectory_20261027_225552.txt`
- Notes: Viewer SDK bag ≠ ROS2 bag; use `scripts/07_convert_realsense_viewer_bag.sh` first.
  Re-record tip: slow translation in a textured room (avoid filming the monitor), 60–90s.

## Next physical capture

1. Prefer ROS2 record on UTM/Linux when possible: `02` → `03` → `04`
2. Or Nano Viewer → scp `.db3` → `07_convert` → `04_rtabmap_offline.sh`
3. Target profile: 640x480 @ 15fps, Motion off on Nano 2GB, slow indoor motion, 60–180s

## Nano Viewer capture #2 (2026-10-27 23:32)

- Source: `bags/nano_20261027/20261027_233229.db3` (~801MB, ~44s)
- Converted: `bags/20261027_233229_ros2`
- Map DB: `maps/rtabmap_20261027_234511.db` — **44 nodes** (full-sequence tracking)
- Trajectory: `maps/trajectory_20261027_234511.txt`
