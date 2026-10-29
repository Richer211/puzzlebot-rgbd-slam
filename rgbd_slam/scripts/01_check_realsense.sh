#!/usr/bin/env bash
# Enumerate RealSense devices inside the container (or any Linux with librealsense).
set -euo pipefail
echo "== rs-enumerate-devices =="
if command -v rs-enumerate-devices >/dev/null 2>&1; then
  rs-enumerate-devices || true
else
  echo "rs-enumerate-devices not found"
fi
echo
echo "== lsusb (Intel 8086) =="
lsusb 2>/dev/null | grep -i 8086 || lsusb 2>/dev/null || echo "lsusb unavailable"
echo
echo "If no D435i appears: on Mac Docker USB passthrough is unsupported."
echo "Plug the camera into a UTM Ubuntu VM, or use scripts/host_check_realsense_macos.sh"
