#!/usr/bin/env bash
# Record RGB + Depth (+ IMU / TF) to rosbag2 under rgbd_slam_data/bags.
set -eo pipefail
set +u
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
set -u

STAMP="$(date +%Y%m%d_%H%M%S)"
OUT_DIR="${OUT_DIR:-/ws/rgbd_slam_data/bags/d435i_${STAMP}}"
DURATION_SEC="${DURATION_SEC:-90}"

mkdir -p "$(dirname "${OUT_DIR}")"

TOPICS=(
  /camera/camera/color/image_raw
  /camera/camera/color/camera_info
  /camera/camera/aligned_depth_to_color/image_raw
  /camera/camera/aligned_depth_to_color/camera_info
  /camera/camera/imu
  /tf
  /tf_static
)

echo "Recording ${DURATION_SEC}s -> ${OUT_DIR}"
echo "Topics:"
printf '  %s\n' "${TOPICS[@]}"

# Discover which topics actually exist (driver namespace may vary)
EXISTING=()
for t in "${TOPICS[@]}"; do
  if ros2 topic list 2>/dev/null | grep -qx "$t"; then
    EXISTING+=("$t")
  fi
done

if [[ ${#EXISTING[@]} -eq 0 ]]; then
  echo "ERROR: no expected camera topics found. Is 02_bringup_d435i.sh running?"
  echo "Current topics:"
  ros2 topic list || true
  exit 1
fi

ros2 bag record -o "${OUT_DIR}" --max-cache-size 0 "${EXISTING[@]}" &
REC_PID=$!
sleep "${DURATION_SEC}"
kill -INT "${REC_PID}" 2>/dev/null || true
wait "${REC_PID}" 2>/dev/null || true

NOTES="/ws/rgbd_slam_data/notes/capture_${STAMP}.md"
cat > "${NOTES}" <<EOF
# Capture notes — ${STAMP}

- Output: \`${OUT_DIR}\`
- Duration: ${DURATION_SEC}s
- Topics recorded:
$(printf -- '- %s\n' "${EXISTING[@]}")
- Suggested motion: slow translation + gentle turns, textured indoor scene
- Target profile: 640x480 @ 15fps (see bringup script env vars)
EOF

echo "Done. Bag: ${OUT_DIR}"
echo "Notes: ${NOTES}"
