# PuzzleBot RGB-D / Visual-Inertial SLAM（Phase 1）

把原来的 Monocular VO 升级为 **D435i RGB-D（+IMU 后续）SLAM**。  
Phase 1 范围：**离线工具链** —— Jetson Nano 实采 + Mac M1 Docker（Ubuntu 22.04 / ROS 2 Humble）**离线 RTAB-Map**。  
**车载采集 + 离线建图已打通**；Wi‑Fi **实时推流建图**仍为可选项（未做）。

旧的 [`../Visual_Odometry_PuzzleBot.py`](../Visual_Odometry_PuzzleBot.py) 保留作 baseline，不迁入 ROS。  
仓库名暂时仍用 PuzzleBot-VO。

## 我们写的 vs 第三方

| 本仓库实现 | 第三方依赖（直接使用） |
|------------|------------------------|
| `docker/` 镜像组装与入口 | ROS 2 Humble |
| `scripts/00`–`07`、`run_host.sh` 等流水线脚本 | Intel **librealsense** / RealSense Viewer |
| Viewer SDK `.db3` → ROS2 bag（深度对齐到彩色） | **realsense2_camera** |
| 离线 `ros2 bag play` + RTAB-Map 启动封装 | **rtabmap** / **rtabmap_ros** |
| `config/`、`rgbd_slam_data/notes/` 采集与验收记录 | |

> 价值在系统集成与可复现流水线，**不是**从零实现一套 SLAM 算法。

## 架构（Phase 1）

```
D435i on Jetson Nano (Viewer .db3)
        │  scp
        ▼
Mac M1  →  Docker linux/amd64  →  convert → rosbag2  →  RTAB-Map offline
           ROS 2 Humble + pyrealsense2 + rtabmap_ros
        │
        ▼
rtabmap_*.db  (view in UTM / rtabmap-databaseViewer)
```

**已验收示例：**

| 采集方式 | 结果 |
|----------|------|
| 手持 Viewer | ~44 s → **44 nodes**（`notes/rtabmap_20261027_234511.md`） |
| **车载** `record_rgbd_low` 640×480@15 | ~30 s → **26 nodes**（`rtabmap_20261104_214621`） |

### 车载结果截图

Graph 俯视轨迹 / 占据示意：

![Robot-mounted RTAB-Map graph](docs/robot_slam_graph.png)

关键帧特征匹配：

![Robot-mounted feature matches](docs/robot_slam_features.jpg)

大 bag / `.db` 不进 git；截图在 `docs/`。

## 重要限制（请先读）

1. **Docker Desktop on Mac 无法把 USB 相机透传进 Linux 容器。**  
   - 容器内：`rs-enumerate-devices` 看不到 D435i 是预期行为。  
   - 本机已装 Homebrew `librealsense`，插上相机后用：  
     `./scripts/host_check_realsense_macos.sh`
2. 工程路径含空格时，Docker 文件共享容易出问题。脚本会把可运行镜像挂载到：  
   `~/puzzlebot_rgbd_slam`（无空格镜像目录）。
3. 镜像使用 `platform: linux/amd64`（QEMU/Rosetta），保证 Intel apt 包可用。

## 一次性准备

```bash
# 1) Docker Desktop 已启动；Settings → Resources → File Sharing
#    至少包含：/Users/ganggang  与本仓库路径

# 2) 构建镜像
cd "rgbd_slam/docker"
docker compose build

# 3)（可选）macOS 主机侧 RealSense 工具
brew install librealsense
./scripts/host_check_realsense_macos.sh
```

## 今天验收：烟雾流水线（无需插相机）

在仓库的 `rgbd_slam` 目录：

```bash
chmod +x scripts/*.sh
# 同步脚本到镜像目录并跑：录 smoke bag → 离线 RTAB-Map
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

成功标志：

- `rgbd_slam_data/bags/smoke_rgbd_*/` 有 rosbag2  
- `rgbd_slam_data/maps/rtabmap_*.db` 非空（示例跑通约 9 个 Node）  
- `rgbd_slam_data/maps/trajectory_*.txt`  
- `rgbd_slam_data/notes/*.md`

## 真实 D435i 采集（Linux / UTM / 日后 Jetson）

Mac Docker **不能**直接采；任选：

| 方式 | 说明 |
|------|------|
| **UTM Ubuntu 22.04** | USB 透传 D435i，装同款 ROS2 Humble + 本目录脚本 |
| **Jetson Nano** | Phase 2：只做驱动采集 + 控车 |
| **本机 brew** | 先确认设备：`rs-enumerate-devices` |

在 **能看到相机的 Linux** 上：

```bash
# 终端 A
bash scripts/02_bringup_d435i.sh          # 640x480@15, IMU on

# 终端 B
DURATION_SEC=90 bash scripts/03_record_bag.sh
```

然后把 bag 拷进 `rgbd_slam_data/bags/`，在 Docker 里：

```bash
bash scripts/04_rtabmap_offline.sh /ws/rgbd_slam_data/bags/<your_bag_dir>
```

### Jetson 上用 RealSense Viewer 录的 `.db3`

Viewer 的单个 `.db3` **不是** ROS2 bag（没有 `metadata.yaml`，话题名也不同）。放到 `bags/` 后先转换再建图：

```bash
# 在 Mac：同步脚本后进容器（或 docker run 挂载 ~/puzzlebot_rgbd_slam）
bash /ws/scripts/07_convert_realsense_viewer_bag.sh \
  /ws/rgbd_slam_data/bags/nano_YYYYMMDD/xxxx.db3 \
  /ws/rgbd_slam_data/bags/xxxx_ros2
bash /ws/scripts/04_rtabmap_offline.sh /ws/rgbd_slam_data/bags/xxxx_ros2
```

推荐采集：光照稳定、纹理丰富、慢速平移+轻转弯，1–3 分钟；Nano 2GB 上 Motion Module 可关。

## 脚本一览

| 脚本 | 作用 |
|------|------|
| `scripts/00_build_and_shell.sh` | 构建并进入容器 |
| `scripts/01_check_realsense.sh` | 容器内枚举 RealSense |
| `scripts/02_bringup_d435i.sh` | 启动 D435i ROS2 驱动 |
| `scripts/03_record_bag.sh` | 录 RGB-D(+IMU) rosbag2 |
| `scripts/04_rtabmap_offline.sh` | bag 回放 + 离线建图 |
| `scripts/05_make_smoke_rgbd_bag.py` | 无相机时合成 RGB-D bag |
| `scripts/06_run_smoke_pipeline.sh` | smoke 端到端 |
| `scripts/07_convert_realsense_viewer_bag.sh` | Viewer SDK `.db3` → ROS2 bag（对齐深度） |
| `scripts/host_check_realsense_macos.sh` | macOS 主机侧查相机 |
| `scripts/run_host.sh` | 同步到 `~/puzzlebot_rgbd_slam` 后进容器 |

配置见 `config/d435i_rtabmap.yaml`。

## Phase 2（下次，原 1B）— 明确不做范围

今天**不实现**：

- Jetson Nano 上车 RealSense 驱动与电机 ROS2 化  
- Wi‑Fi 实时推 RGB-D 到外机  
- 外机 live RTAB-Map / 回环在线运行  
- VIO（IMU 紧耦合）调参与外参标定  

Phase 2 原则：Nano 2GB 只做采集+控车+压缩/降频；重计算仍在外机（本 Docker 或日后 x86 Ubuntu）。

## 目录

```
rgbd_slam/
  docker/           Dockerfile + compose
  scripts/          bringup / record / convert / rtabmap / smoke
  config/           话题与 QoS 配置
  rgbd_slam_data/
    bags/           rosbag2 metadata（*.db3 本地保留，不提交）
    maps/           trajectory_*.txt（*.db 本地保留，不提交）
    notes/          采集与建图备注
  README.md
```

## Git 里有什么 / 没有什么

**提交：** 脚本、Docker、配置、notes、trajectory 文本、smoke 的 `metadata.yaml`。  
**不提交：** Viewer/ROS2 大 `.db3`、RTAB-Map `.db`、Nano 原始录像、`_tmp_blobs/`。  
本地完整产物默认在 `~/puzzlebot_rgbd_slam/rgbd_slam_data/`（Docker 挂载镜像目录）。
