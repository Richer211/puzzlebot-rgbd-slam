#!/usr/bin/env bash
# Build the ROS2/RTAB-Map image and open an interactive shell.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "${ROOT}/docker"
docker compose build
docker compose run --rm slam bash
