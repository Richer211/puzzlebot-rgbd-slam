#!/usr/bin/env bash
# Sync project tree to a no-space path Docker can mount, then run a command in the image.
set -eo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MIRROR="${MIRROR:-$HOME/puzzlebot_rgbd_slam}"
export DOCKER_HOST="${DOCKER_HOST:-unix://$HOME/.docker/run/docker.sock}"

mkdir -p "${MIRROR}"
# Never --delete data artifacts; only refresh code/config into the mirror.
rsync -a --exclude '.DS_Store' "${ROOT}/scripts/" "${MIRROR}/scripts/"
rsync -a --exclude '.DS_Store' "${ROOT}/config/" "${MIRROR}/config/"
rsync -a --exclude '.DS_Store' "${ROOT}/docker/" "${MIRROR}/docker/"
mkdir -p "${MIRROR}/rgbd_slam_data/bags" "${MIRROR}/rgbd_slam_data/maps" "${MIRROR}/rgbd_slam_data/notes"

CMD="${*:-bash}"
docker run --rm -it --platform=linux/amd64 \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" \
  -e WITH_IMU="${WITH_IMU:-0}" -e USE_IMU="${USE_IMU:-0}" -e RTAB_CFG="${RTAB_CFG:-}" \
  -v "${MIRROR}/rgbd_slam_data:/ws/rgbd_slam_data" \
  -v "${MIRROR}/scripts:/ws/scripts:ro" \
  -v "${MIRROR}/config:/ws/config:ro" \
  puzzlebot-rgbd-slam:humble \
  bash -lc "${CMD}"

# Copy results back into the workspace tree
rsync -a "${MIRROR}/rgbd_slam_data/" "${ROOT}/rgbd_slam_data/"
