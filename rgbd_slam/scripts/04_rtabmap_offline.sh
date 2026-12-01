#!/usr/bin/env bash
# Replay a rosbag2 and run RTAB-Map RGB-D offline mapping (headless).
set -eo pipefail
set +u
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
set -u

BAG_PATH="${1:-}"
if [[ -z "${BAG_PATH}" ]]; then
  BAG_PATH="$(ls -1dt /ws/rgbd_slam_data/bags/*/ 2>/dev/null | head -1 || true)"
fi
if [[ -z "${BAG_PATH}" || ! -d "${BAG_PATH}" ]]; then
  echo "Usage: $0 /ws/rgbd_slam_data/bags/<bag_dir>"
  ls -la /ws/rgbd_slam_data/bags || true
  exit 1
fi
BAG_PATH="${BAG_PATH%/}"

STAMP="$(date +%Y%m%d_%H%M%S)"
DB_PATH="/ws/rgbd_slam_data/maps/rtabmap_${STAMP}.db"
TRAJ_PATH="/ws/rgbd_slam_data/maps/trajectory_${STAMP}.txt"
RATE="${RATE:-0.5}"

COLOR_TOPIC="/camera/camera/color/image_raw"
DEPTH_TOPIC="/camera/camera/aligned_depth_to_color/image_raw"
COLOR_INFO="/camera/camera/color/camera_info"

BAG_INFO="$(ros2 bag info "${BAG_PATH}" 2>/dev/null || true)"
if echo "${BAG_INFO}" | grep -Fq "Topic: /camera/camera/color/image_raw"; then
  :
elif echo "${BAG_INFO}" | grep -Fq "Topic: /camera/color/image_raw"; then
  COLOR_TOPIC="/camera/color/image_raw"
  DEPTH_TOPIC="/camera/aligned_depth_to_color/image_raw"
  COLOR_INFO="/camera/color/camera_info"
fi

echo "Bag:   ${BAG_PATH}"
echo "DB:    ${DB_PATH}"
echo "Color: ${COLOR_TOPIC}"
echo "Depth: ${DEPTH_TOPIC}"
echo "${BAG_INFO}" | head -n 30

ros2 daemon stop >/dev/null 2>&1 || true

# Ensure camera_link -> optical exists even if bag /tf_static QoS is wrong.
python3 - <<'TFPUB' &
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

rclpy.init()
node = Node("offline_camera_tf")
br = StaticTransformBroadcaster(node)
t = TransformStamped()
t.header.stamp = node.get_clock().now().to_msg()
t.header.frame_id = "camera_link"
t.child_frame_id = "camera_color_optical_frame"
t.transform.rotation.w = 1.0
br.sendTransform(t)
rclpy.spin(node)
TFPUB
TF_PID=$!

IMU_PID=""
LAUNCH_EXTRA=()
if [[ "${USE_IMU:-0}" == "1" ]]; then
  # RTAB-Map needs orientation in the Imu message; derive it from raw gyro+accel.
  ros2 run imu_filter_madgwick imu_filter_madgwick_node --ros-args \
    -p use_mag:=false -p publish_tf:=false -p world_frame:=enu -p use_sim_time:=true \
    -r imu/data_raw:=/camera/camera/imu -r imu/data:=/imu/data &
  IMU_PID=$!
  LAUNCH_EXTRA=(imu_topic:=/imu/data wait_imu_to_init:=true)
fi
if [[ -n "${RTAB_CFG:-}" ]]; then
  LAUNCH_EXTRA+=(cfg:="${RTAB_CFG}")
fi

# Do not set odom_frame_id — let rtabmap subscribe to /rtabmap/odom from rgbd_odometry.
ros2 launch rtabmap_launch rtabmap.launch.py "${LAUNCH_EXTRA[@]}" \
  args:="--delete_db_on_start" \
  database_path:="${DB_PATH}" \
  frame_id:=camera_link \
  rgb_topic:="${COLOR_TOPIC}" \
  depth_topic:="${DEPTH_TOPIC}" \
  camera_info_topic:="${COLOR_INFO}" \
  approx_sync:=true \
  approx_sync_max_interval:=0.1 \
  qos:=1 \
  visual_odometry:=true \
  rviz:=false \
  rtabmap_viz:=false \
  use_sim_time:=true &
RTAB_PID=$!

cleanup() {
  kill -INT "${RTAB_PID}" 2>/dev/null || true
  kill -INT "${TF_PID}" 2>/dev/null || true
  [[ -n "${IMU_PID}" ]] && kill -INT "${IMU_PID}" 2>/dev/null || true
  sleep 1
  kill -TERM "${RTAB_PID}" 2>/dev/null || true
  kill -TERM "${TF_PID}" 2>/dev/null || true
  wait "${RTAB_PID}" 2>/dev/null || true
  wait "${TF_PID}" 2>/dev/null || true
}
trap cleanup EXIT

echo "Waiting for rgbd_odometry..."
for _ in $(seq 1 60); do
  if ros2 node list 2>/dev/null | grep -q rgbd_odometry; then
    echo "rgbd_odometry is up"
    break
  fi
  sleep 1
done
sleep 3

echo "Playing bag at rate ${RATE} (with /clock)..."
ros2 bag play "${BAG_PATH}" --rate "${RATE}" --clock
PLAY_RC=$?
echo "bag play exit: ${PLAY_RC}"
sleep 8

python3 - <<PY
import os, sqlite3
db = "${DB_PATH}"
traj = "${TRAJ_PATH}"
note = "/ws/rgbd_slam_data/notes/rtabmap_${STAMP}.md"
nodes = 0
if os.path.exists(db):
    con = sqlite3.connect(db)
    cur = con.cursor()
    try:
        nodes = cur.execute("SELECT COUNT(*) FROM Node").fetchone()[0]
    except Exception as e:
        print("DB query failed:", e)
    try:
        rows = cur.execute("SELECT id, map_id, weight, stamp FROM Node ORDER BY id").fetchall()
        with open(traj, "w", encoding="utf-8") as f:
            f.write("# id map_id weight stamp\n")
            for r in rows:
                f.write(" ".join(str(x) for x in r) + "\n")
        print("Wrote trajectory index:", traj, "rows=", len(rows))
    except Exception as e:
        print("Trajectory export limited:", e)
        open(traj, "w", encoding="utf-8").write(f"# nodes={nodes}\n")
    con.close()
else:
    print("WARNING: DB was not created:", db)
    open(traj, "w", encoding="utf-8").write("# no database\n")

bag_path = """${BAG_PATH}"""
color = """${COLOR_TOPIC}"""
depth = """${DEPTH_TOPIC}"""
stamp = """${STAMP}"""
with open(note, "w", encoding="utf-8") as f:
    f.write(
        "# RTAB-Map offline run — {stamp}\n\n"
        "- Bag: {bag}\n"
        "- Database: {db}\n"
        "- Trajectory index: {traj}\n"
        "- Nodes in DB: {nodes}\n"
        "- Mode: RGB-D VO + mapping (headless, qos=RELIABLE)\n"
        "- Color topic: {color}\n"
        "- Depth topic: {depth}\n".format(
            stamp=stamp, bag=bag_path, db=db, traj=traj,
            nodes=nodes, color=color, depth=depth,
        )
    )
print("Nodes in DB:", nodes)
if nodes <= 0:
    raise SystemExit(2)
PY

echo "Done. Map DB: ${DB_PATH}"
ls -lah "${DB_PATH}" "${TRAJ_PATH}" || true
trap - EXIT
cleanup
