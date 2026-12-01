# Run notes

## Environment

- Host: Mac M1, Docker Desktop, image `puzzlebot-rgbd-slam:humble` (`linux/amd64`)
- Robot: PuzzleBot + Jetson Nano 2GB + RealSense D435i (USB 3.2)
- Capture on Nano; mapping in Docker

## Smoke (no camera)

- Bag: `smoke_rgbd_20261023_152303`
- Map: `rtabmap_20261023_152318` — 9 nodes

## Handheld D435i

- Source Viewer `.db3` → converted ROS 2 bag
- Map: `rtabmap_20261027_234511` — **44 nodes**

## On-robot D435i

- `drive_20261104_212743.db3`, 640×480 @ 15 FPS, ~30 s, no manual repositioning
- Converted: `drive_20261104_212743_ros2` (402 frames)
- Map: `rtabmap_20261104_214621` — **26 nodes**
- Earlier figures for this run were replaced by the loop run below.

## On-robot loop

- `loop_low.db3`, 424×240 @ 15 FPS, 202 s, 3032 colour/depth frames, no frame gaps over 0.15 s
- Map: `rtabmap_20261130_224838` — 202 stored nodes, **70 linked**, one graph, path 5.14 m
- Loop closure: node 183 (t = 183 s) ↔ node 21 (t = 21 s); odometry gap about 5 cm
- Used `config/rtabmap_reset.ini` (`Odom/ResetCountdown=1`). Default odometry lost tracking on the opening frames.
- Figures: `docs/loop_trajectory.png`, `docs/loop_closure_match.jpg`, `docs/loop_cloud.jpg`, `docs/loop_grid.png`
