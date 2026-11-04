# RGB-D offline SLAM pipeline

Jetson Nano captures RealSense D435i RGB-D; a Mac (Docker, ROS 2 Humble) converts bags and runs **RTAB-Map** offline.

Monocular VO baseline lives in the repo root (`Visual_Odometry_PuzzleBot.py`) and is not migrated into ROS.

## Architecture

```
PuzzleBot + Nano + D435i  →  .db3 capture
        │  scp / rsync
        ▼
Mac Docker (linux/amd64)  →  convert (align depth→colour)  →  rosbag2
        │
        ▼
RTAB-Map offline  →  rtabmap_*.db  (view with rtabmap-databaseViewer)
```

### Validated runs

| Capture | Result |
|---------|--------|
| Handheld Viewer | ~44 s → **44 nodes** |
| On-robot, 640×480@15 | ~30 s → **26 nodes** |

![Graph view](docs/robot_slam_graph.png)

![Feature matches](docs/robot_slam_features.jpg)

## Limits

1. Docker Desktop on Mac cannot pass USB cameras into the container. Capture on Nano (or other Linux); process in Docker.
2. Paths with spaces break some Docker file shares. Runtime mounts use `~/puzzlebot_rgbd_slam`.
3. Image is `platform: linux/amd64` for Intel ROS apt packages (QEMU on Apple Silicon).

## Setup

```bash
cd rgbd_slam/docker
docker compose build
# optional on macOS host:
# brew install librealsense && ../scripts/host_check_realsense_macos.sh
```

## Smoke test (no camera)

```bash
cd rgbd_slam
chmod +x scripts/*.sh
ROOT="$(pwd)"
MIRROR="$HOME/puzzlebot_rgbd_slam"
mkdir -p "$MIRROR/rgbd_slam_data"/{bags,maps,notes}
rsync -a scripts/ "$MIRROR/scripts/"
rsync -a config/  "$MIRROR/config/"
export DOCKER_HOST=unix://$HOME/.docker/run/docker.sock
docker run --rm --platform=linux/amd64 \
  -e ROS_DOMAIN_ID=42 \
  -v "$MIRROR/rgbd_slam_data:/ws/rgbd_slam_data" \
  -v "$MIRROR/scripts:/ws/scripts:ro" \
  -v "$MIRROR/config:/ws/config:ro" \
  puzzlebot-rgbd-slam:humble \
  bash /ws/scripts/06_run_smoke_pipeline.sh
rsync -a "$MIRROR/rgbd_slam_data/" "$ROOT/rgbd_slam_data/"
```

## RealSense Viewer / SDK `.db3` (Jetson)

SDK bags are not ROS 2 bags. Convert, then map:

```bash
bash /ws/scripts/07_convert_realsense_viewer_bag.sh \
  /ws/rgbd_slam_data/bags/<name>.db3 \
  /ws/rgbd_slam_data/bags/<name>_ros2
bash /ws/scripts/04_rtabmap_offline.sh /ws/rgbd_slam_data/bags/<name>_ros2
```

On Nano 2GB prefer **640×480 @ 15 FPS**, Motion/IMU off while recording.

## Scripts

| Script | Role |
|--------|------|
| `00_build_and_shell.sh` | Build image and open a shell |
| `01_check_realsense.sh` | Enumerate devices in container |
| `02_bringup_d435i.sh` | Start `realsense2_camera` |
| `03_record_bag.sh` | Record ROS 2 RGB-D bag |
| `04_rtabmap_offline.sh` | Play bag + RTAB-Map |
| `05_make_smoke_rgbd_bag.py` | Synthetic RGB-D bag |
| `06_run_smoke_pipeline.sh` | Smoke end-to-end |
| `07_convert_realsense_viewer_bag.*` | SDK `.db3` → ROS 2 bag |
| `host_check_realsense_macos.sh` | Host-side device check |
| `run_host.sh` | Sync to `~/puzzlebot_rgbd_slam` and run |

Config: `config/d435i_rtabmap.yaml`.

## Optional next steps

Live Wi-Fi streaming and on-host RTAB-Map visualization while driving are not in this repo yet. Wheel odometry fusion and VIO are also left for later work.

## Layout

```
rgbd_slam/
  docker/            Dockerfile, compose, entrypoint
  scripts/           capture / convert / map
  config/            topics and QoS
  docs/              result figures
  rgbd_slam_data/
    bags/            metadata only in git
    maps/            trajectory_*.txt in git
    notes/           run notes
```
