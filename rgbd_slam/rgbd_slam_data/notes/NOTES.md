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
- Figures: `docs/robot_slam_graph.png`, `docs/robot_slam_features.jpg`
