#!/usr/bin/env bash
# macOS host-side RealSense check (Docker Desktop cannot see USB cameras).
set -euo pipefail

echo "== USB devices (system_profiler) =="
system_profiler SPUSBDataType 2>/dev/null | rg -i "Intel|RealSense|Depth|8086" -A 8 || echo "No Intel/RealSense match. Is the D435i plugged into a USB3 port?"

echo
if command -v rs-enumerate-devices >/dev/null 2>&1; then
  echo "== rs-enumerate-devices =="
  rs-enumerate-devices
elif command -v brew >/dev/null 2>&1; then
  echo "librealsense not installed. Install with:"
  echo "  brew install librealsense"
  echo "Then re-run this script."
else
  echo "Homebrew not found. Install Homebrew, then: brew install librealsense"
fi
