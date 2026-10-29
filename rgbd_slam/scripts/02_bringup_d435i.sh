#!/usr/bin/env bash
# Launch D435i ROS 2 driver at modest resolution (Linux / UTM / Jetson).
set -eo pipefail
set +u
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
set -u

WIDTH="${WIDTH:-640}"
HEIGHT="${HEIGHT:-480}"
FPS="${FPS:-15}"
ENABLE_IMU="${ENABLE_IMU:-true}"

echo "Starting D435i: ${WIDTH}x${HEIGHT}@${FPS}, imu=${ENABLE_IMU}"
exec ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=camera \
  camera_name:=camera \
  enable_color:=true \
  enable_depth:=true \
  enable_gyro:=${ENABLE_IMU} \
  enable_accel:=${ENABLE_IMU} \
  unite_imu_method:=2 \
  enable_sync:=true \
  align_depth.enable:=true \
  depth_module.depth_profile:=${WIDTH},${HEIGHT},${FPS} \
  rgb_camera.color_profile:=${WIDTH},${HEIGHT},${FPS}
