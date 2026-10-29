#!/usr/bin/env bash
# End-to-end smoke: synthetic RGB-D bag -> RTAB-Map offline DB.
set -eo pipefail
set +u
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
set -u

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

echo "[1/2] Creating smoke RGB-D bag..."
python3 /ws/scripts/05_make_smoke_rgbd_bag.py

BAG_PATH="$(ls -1dt /ws/rgbd_slam_data/bags/smoke_rgbd_*/ 2>/dev/null | head -1)"
if [[ -z "${BAG_PATH}" ]]; then
  echo "ERROR: smoke bag not found"
  exit 1
fi
echo "Bag: ${BAG_PATH}"
ros2 bag info "${BAG_PATH}" || true

echo "[2/2] Running RTAB-Map offline..."
bash /ws/scripts/04_rtabmap_offline.sh "${BAG_PATH}"

echo "Artifacts:"
ls -la /ws/rgbd_slam_data/bags | tail -n 10
ls -la /ws/rgbd_slam_data/maps | tail -n 20
ls -la /ws/rgbd_slam_data/notes | tail -n 20
