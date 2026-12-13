# RGB-D offline SLAM pipeline

Jetson Nano captures RealSense D435i RGB-D; a Mac (Docker, ROS 2 Humble) converts bags and runs **RTAB-Map** offline.

Monocular VO coursework baseline lives in [`../baseline/`](../baseline/) and is not migrated into ROS.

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
| On-robot, 640×480@15 | ~30 s → **26 stored nodes**. The SD card wrote ~17 MB/s, frames were dropped, and the map split. |
| On-robot loop, 424×240@15 | 202 s, 3032 frames → **202 stored / 70 linked** poses, one graph, path **5.14 m**, loop closure (node 183 ↔ 21) |

Top-down trajectory. Green is the start, the open circle is the end (~5 cm apart), and the short red link is the loop closure.

![Top-down trajectory](docs/loop_trajectory.png)

Loop closure: the same view at t = 183 s (left) and t = 21 s (right).

![Loop-closure matches](docs/loop_closure_match.jpg)

Assembled cloud from the 70 linked nodes.

![Assembled cloud](docs/loop_cloud.jpg)

Occupancy grid from the same map, 5 cm cells. White is free, black is occupied, gray is unknown.

![Occupancy grid](docs/loop_grid.png)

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

On Nano 2GB record **424×240 @ 15 FPS**. Raw 640×480 RGB-D is about 23 MB/s; this board's SD card sustained about 17 MB/s and dropped frames. This map is RGB-D only (`config/rtabmap_reset.ini`, `Odom/ResetCountdown=1`). Pass it with `RTAB_CFG=/ws/config/rtabmap_reset.ini`.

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
  export/            pose file for the Unity showcase
  config/            topics and QoS
  docs/              result figures
  rgbd_slam_data/
    bags/            metadata only in git
    maps/            trajectory_*.txt in git
    notes/           run notes
```
