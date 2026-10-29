#!/usr/bin/env python3
"""Publish a short synthetic RGB-D sequence and record rosbag2 for pipeline smoke tests."""
from __future__ import annotations

import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster


# Reliable + keep-last so rosbag2 under QEMU does not drop large color frames
RECORD_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)


def stamp_now(node: Node) -> Time:
    return node.get_clock().now().to_msg()


class SmokeRGBD(Node):
    def __init__(self, frames: int = 90, fps: float = 10.0) -> None:
        super().__init__("smoke_rgbd_publisher")
        self.frames = frames
        self.period = 1.0 / fps
        self.i = 0
        # Smaller frames: faster + more reliable under amd64 emulation on M1
        self.w = 320
        self.h = 240
        self.fx = 262.5
        self.fy = 262.5
        self.cx = self.w / 2.0
        self.cy = self.h / 2.0
        self.done = False

        self.pub_color = self.create_publisher(
            Image, "/camera/camera/color/image_raw", RECORD_QOS
        )
        self.pub_depth = self.create_publisher(
            Image, "/camera/camera/aligned_depth_to_color/image_raw", RECORD_QOS
        )
        self.pub_cinfo = self.create_publisher(
            CameraInfo, "/camera/camera/color/camera_info", RECORD_QOS
        )
        self.pub_dinfo = self.create_publisher(
            CameraInfo, "/camera/camera/aligned_depth_to_color/camera_info", RECORD_QOS
        )
        self.tf_static = StaticTransformBroadcaster(self)
        self._publish_static_tf()
        self.timer = self.create_timer(self.period, self.tick)

    def _publish_static_tf(self) -> None:
        t = TransformStamped()
        t.header.stamp = stamp_now(self)
        t.header.frame_id = "camera_link"
        t.child_frame_id = "camera_color_optical_frame"
        # Optical frame convention: z forward — keep identity for smoke test simplicity
        t.transform.rotation.w = 1.0
        self.tf_static.sendTransform(t)

    def _camera_info(self, stamp: Time, frame_id: str) -> CameraInfo:
        msg = CameraInfo()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.height = self.h
        msg.width = self.w
        msg.distortion_model = "plumb_bob"
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        msg.k = [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy, 0.0, 0.0, 1.0]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [
            self.fx, 0.0, self.cx, 0.0,
            0.0, self.fy, self.cy, 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]
        return msg

    def tick(self) -> None:
        if self.i >= self.frames:
            self.get_logger().info("Finished publishing smoke frames")
            self.done = True
            self.timer.cancel()
            return

        stamp = stamp_now(self)
        xs = np.linspace(0, 8 * math.pi, self.w, dtype=np.float32)
        ys = np.linspace(0, 6 * math.pi, self.h, dtype=np.float32)
        xv, yv = np.meshgrid(xs, ys)
        phase = self.i * 0.35
        gray = (127 + 80 * np.sin(xv + phase) * np.cos(yv - phase * 0.5)).astype(np.uint8)
        # Add a moving vertical bar for stronger feature tracks
        bar_x = int((self.i * 3) % self.w)
        gray[:, max(0, bar_x - 3) : min(self.w, bar_x + 3)] = 255
        color = np.stack(
            [gray, np.roll(gray, 5, axis=1), np.roll(gray, 11, axis=0)], axis=2
        )

        depth_m = (1.8 - 0.006 * self.i) + 0.12 * np.sin(xv * 0.25 + phase)
        depth_m = np.clip(depth_m, 0.4, 5.0)
        depth_mm = (depth_m * 1000.0).astype(np.uint16)

        color_msg = Image()
        color_msg.header = Header(stamp=stamp, frame_id="camera_color_optical_frame")
        color_msg.height = self.h
        color_msg.width = self.w
        color_msg.encoding = "rgb8"
        color_msg.is_bigendian = 0
        color_msg.step = self.w * 3
        color_msg.data = color.tobytes()

        depth_msg = Image()
        depth_msg.header = Header(stamp=stamp, frame_id="camera_color_optical_frame")
        depth_msg.height = self.h
        depth_msg.width = self.w
        depth_msg.encoding = "16UC1"
        depth_msg.is_bigendian = 0
        depth_msg.step = self.w * 2
        depth_msg.data = depth_mm.tobytes()

        self.pub_color.publish(color_msg)
        self.pub_depth.publish(depth_msg)
        self.pub_cinfo.publish(self._camera_info(stamp, "camera_color_optical_frame"))
        self.pub_dinfo.publish(self._camera_info(stamp, "camera_color_optical_frame"))
        self.i += 1


def main() -> int:
    out_root = Path(os.environ.get("OUT_ROOT", "/ws/rgbd_slam_data/bags"))
    out_root.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out_dir = out_root / f"smoke_rgbd_{stamp}"

    topics = [
        "/camera/camera/color/image_raw",
        "/camera/camera/color/camera_info",
        "/camera/camera/aligned_depth_to_color/image_raw",
        "/camera/camera/aligned_depth_to_color/camera_info",
        "/tf_static",
    ]

    rclpy.init()
    node = SmokeRGBD(frames=int(os.environ.get("SMOKE_FRAMES", "90")), fps=10.0)
    rec = subprocess.Popen(["ros2", "bag", "record", "-o", str(out_dir), *topics])
    time.sleep(2.0)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        time.sleep(1.5)
        rec.send_signal(signal.SIGINT)
        try:
            rec.wait(timeout=20)
        except subprocess.TimeoutExpired:
            rec.kill()
        node.destroy_node()
        rclpy.shutdown()

    notes = Path("/ws/rgbd_slam_data/notes") / f"capture_smoke_{stamp}.md"
    notes.parent.mkdir(parents=True, exist_ok=True)
    notes.write_text(
        f"""# Smoke RGB-D capture — {stamp}

- Output: `{out_dir}`
- Source: synthetic publisher (no physical D435i; Mac Docker has no USB)
- Resolution: 320x240 @ 10fps
- Purpose: validate rosbag2 + RTAB-Map offline pipeline on M1 Docker
- Replace with real D435i bag via `03_record_bag.sh` on Linux/UTM/Jetson
""",
        encoding="utf-8",
    )
    print(f"Smoke bag written to {out_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
