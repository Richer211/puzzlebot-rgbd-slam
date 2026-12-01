#!/usr/bin/env bash
# Convert RealSense Viewer SDK .db3 -> ROS2 bag dir usable by 04_rtabmap_offline.sh
set -eo pipefail
set +u
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
set -u

SRC="${1:-}"
OUT="${2:-}"
if [[ -z "${SRC}" ]]; then
  SRC="$(ls -1t /ws/rgbd_slam_data/bags/nano_*/*.db3 2>/dev/null | head -1 || true)"
fi
if [[ -z "${SRC}" || ! -f "${SRC}" ]]; then
  echo "Usage: $0 /ws/rgbd_slam_data/bags/<viewer>.db3 [/ws/rgbd_slam_data/bags/<out_dir>]"
  exit 1
fi
if [[ -z "${OUT}" ]]; then
  base="$(basename "${SRC}" .db3)"
  OUT="/ws/rgbd_slam_data/bags/${base}_ros2"
fi

python3 - <<'PY'
import importlib
import subprocess
import sys
try:
    importlib.import_module("pyrealsense2")
except ImportError:
    subprocess.check_call([sys.executable, "-m", "pip", "install", "--quiet", "pyrealsense2"])
PY

IMU_FLAG=""
if [[ "${WITH_IMU:-0}" == "1" ]]; then
  IMU_FLAG="--imu"
fi
python3 /ws/scripts/07_convert_realsense_viewer_bag.py "${SRC}" "${OUT}" ${IMU_FLAG}
echo "---- ros2 bag info ----"
ros2 bag info "${OUT}" | head -n 40
echo "OK: ${OUT}"
