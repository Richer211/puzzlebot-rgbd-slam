#!/usr/bin/env python3
"""Convert a RealSense Viewer SDK .db3 into a ROS 2 Humble rosbag2 for RTAB-Map.

Uses pyrealsense2 playback + align(depth→color) so RGB-D geometry matches
what RTAB-Map expects on /camera/camera/aligned_depth_to_color/*.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np
import pyrealsense2 as rs
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import serialize_message
from rosbag2_py import (
    ConverterOptions,
    SequentialWriter,
    StorageOptions,
    TopicMetadata,
)
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage


COLOR_TOPIC = "/camera/camera/color/image_raw"
DEPTH_TOPIC = "/camera/camera/aligned_depth_to_color/image_raw"
COLOR_INFO = "/camera/camera/color/camera_info"
DEPTH_INFO = "/camera/camera/aligned_depth_to_color/camera_info"
TF_TOPIC = "/tf_static"
IMU_TOPIC = "/camera/camera/imu"

QOS_VOLATILE_RELIABLE = (
    "- history: 3\n  depth: 10\n  reliability: 1\n  durability: 2\n"
    "  deadline:\n    sec: 9223372036\n    nsec: 854775807\n"
    "  lifespan:\n    sec: 9223372036\n    nsec: 854775807\n"
    "  liveliness: 1\n  liveliness_lease_duration:\n    sec: 9223372036\n"
    "    nsec: 854775807\n  avoid_ros_namespace_conventions: false"
)
QOS_TRANSIENT_LOCAL = (
    "- history: 3\n  depth: 1\n  reliability: 1\n  durability: 1\n"
    "  deadline:\n    sec: 9223372036\n    nsec: 854775807\n"
    "  lifespan:\n    sec: 9223372036\n    nsec: 854775807\n"
    "  liveliness: 1\n  liveliness_lease_duration:\n    sec: 9223372036\n"
    "    nsec: 854775807\n  avoid_ros_namespace_conventions: false"
)


def _stamp_from_ms(ts_ms: float) -> Time:
    # RealSense timestamps are milliseconds (domain clock).
    ns = int(round(float(ts_ms) * 1_000_000.0))
    if ns < 0:
        ns = 0
    t = Time()
    t.sec = ns // 1_000_000_000
    t.nanosec = ns % 1_000_000_000
    return t


def _ns_from_ms(ts_ms: float) -> int:
    ns = int(round(float(ts_ms) * 1_000_000.0))
    return max(ns, 0)


def _camera_info_from_intrinsics(intr, stamp: Time, frame_id: str) -> CameraInfo:
    msg = CameraInfo()
    msg.header = Header(stamp=stamp, frame_id=frame_id)
    msg.height = int(intr.height)
    msg.width = int(intr.width)
    msg.distortion_model = "plumb_bob"
    # rs.intrinsics: coeffs[5]
    msg.d = [float(c) for c in list(intr.coeffs)]
    fx, fy, ppx, ppy = float(intr.fx), float(intr.fy), float(intr.ppx), float(intr.ppy)
    msg.k = [fx, 0.0, ppx, 0.0, fy, ppy, 0.0, 0.0, 1.0]
    msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    msg.p = [fx, 0.0, ppx, 0.0, 0.0, fy, ppy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return msg


def _static_tf(stamp: Time) -> TFMessage:
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = "camera_link"
    t.child_frame_id = "camera_color_optical_frame"
    t.transform.rotation.w = 1.0
    out = TFMessage()
    out.transforms = [t]
    return out


def _imu_msg(gyro, accel, stamp: Time, frame_id: str) -> Imu:
    msg = Imu()
    msg.header = Header(stamp=stamp, frame_id=frame_id)
    msg.orientation_covariance[0] = -1.0
    msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro
    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
    return msg


def convert(src_db3: Path, out_dir: Path, with_imu: bool = False) -> None:
    if not src_db3.is_file():
        raise FileNotFoundError(src_db3)
    if out_dir.exists():
        raise FileExistsError(f"Output already exists: {out_dir}")
    out_dir.parent.mkdir(parents=True, exist_ok=True)

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device_from_file(str(src_db3), repeat_playback=False)
    # Recordings may list Gyro/Accel profiles with zero frames, which stalls the pipeline.
    config.enable_stream(rs.stream.color)
    config.enable_stream(rs.stream.depth)
    if with_imu:
        config.enable_stream(rs.stream.accel)
        config.enable_stream(rs.stream.gyro)
    profile = pipeline.start(config)
    playback = profile.get_device().as_playback()
    playback.set_real_time(False)
    align = rs.align(rs.stream.color)

    writer = SequentialWriter()
    writer.open(
        StorageOptions(uri=str(out_dir), storage_id="sqlite3"),
        ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )
    for name, typ, qos in (
        (COLOR_TOPIC, "sensor_msgs/msg/Image", QOS_VOLATILE_RELIABLE),
        (DEPTH_TOPIC, "sensor_msgs/msg/Image", QOS_VOLATILE_RELIABLE),
        (COLOR_INFO, "sensor_msgs/msg/CameraInfo", QOS_VOLATILE_RELIABLE),
        (DEPTH_INFO, "sensor_msgs/msg/CameraInfo", QOS_VOLATILE_RELIABLE),
        (TF_TOPIC, "tf2_msgs/msg/TFMessage", QOS_TRANSIENT_LOCAL),
    ) + (((IMU_TOPIC, "sensor_msgs/msg/Imu", QOS_VOLATILE_RELIABLE),) if with_imu else ()):
        writer.create_topic(
            TopicMetadata(
                name=name,
                type=typ,
                serialization_format="cdr",
                offered_qos_profiles=qos,
            )
        )

    n_color = 0
    n_depth = 0
    wrote_tf = False
    origin_ms = None
    last_ms = None
    n_imu = 0
    last_accel = None
    t0 = time.time()
    # Playback end is signaled by runtime error on wait_for_frames.
    while True:
        try:
            frames = pipeline.wait_for_frames(1000)
        except RuntimeError:
            break
        if not frames:
            break
        if with_imu:
            for f in frames:
                if not f.is_motion_frame():
                    continue
                d = f.as_motion_frame().get_motion_data()
                xyz = (float(d.x), float(d.y), float(d.z))
                if f.get_profile().stream_type() == rs.stream.accel:
                    last_accel = xyz
                    continue
                # Gyro drives the output rate; pair it with the latest accel sample.
                if last_accel is None or origin_ms is None:
                    continue
                rel_ms = float(f.get_timestamp()) - origin_ms
                if rel_ms < 0:
                    continue
                imu = _imu_msg(xyz, last_accel, _stamp_from_ms(rel_ms), "camera_link")
                writer.write(IMU_TOPIC, serialize_message(imu), _ns_from_ms(rel_ms))
                n_imu += 1
        if not frames.get_color_frame() or not frames.get_depth_frame():
            continue
        aligned = align.process(frames)
        color_frame = aligned.get_color_frame()
        depth_frame = aligned.get_depth_frame()
        if not color_frame or not depth_frame:
            continue

        ts_ms = float(color_frame.get_timestamp())
        if ts_ms == last_ms:
            continue
        last_ms = ts_ms
        if origin_ms is None:
            origin_ms = ts_ms
        rel_ms = ts_ms - origin_ms
        stamp = _stamp_from_ms(rel_ms)
        bag_ns = _ns_from_ms(rel_ms)

        color = np.asanyarray(color_frame.get_data())
        if color.ndim == 2:
            # grayscale unlikely; keep as-is
            enc = "mono8"
            step = color.shape[1]
        else:
            # Viewer bags are typically RGB
            if color.shape[2] == 3:
                enc = "rgb8"
                step = color.shape[1] * 3
            else:
                enc = "rgba8"
                step = color.shape[1] * 4

        depth = np.asanyarray(depth_frame.get_data())
        if depth.dtype != np.uint16:
            depth = depth.astype(np.uint16)

        # camera_link avoids TF lookup races under use_sim_time bag playback.
        frame_id = "camera_link"
        color_msg = Image()
        color_msg.header = Header(stamp=stamp, frame_id=frame_id)
        color_msg.height, color_msg.width = int(color.shape[0]), int(color.shape[1])
        color_msg.encoding = enc
        color_msg.is_bigendian = 0
        color_msg.step = int(step)
        color_msg.data = color.tobytes()

        depth_msg = Image()
        depth_msg.header = Header(stamp=stamp, frame_id=frame_id)
        depth_msg.height, depth_msg.width = int(depth.shape[0]), int(depth.shape[1])
        depth_msg.encoding = "16UC1"
        depth_msg.is_bigendian = 0
        depth_msg.step = int(depth.shape[1] * 2)
        depth_msg.data = depth.tobytes()

        intr = color_frame.profile.as_video_stream_profile().get_intrinsics()
        cinfo = _camera_info_from_intrinsics(intr, stamp, frame_id)
        dinfo = _camera_info_from_intrinsics(intr, stamp, frame_id)

        if not wrote_tf:
            writer.write(TF_TOPIC, serialize_message(_static_tf(stamp)), bag_ns)
            wrote_tf = True

        writer.write(COLOR_TOPIC, serialize_message(color_msg), bag_ns)
        writer.write(DEPTH_TOPIC, serialize_message(depth_msg), bag_ns)
        writer.write(COLOR_INFO, serialize_message(cinfo), bag_ns)
        writer.write(DEPTH_INFO, serialize_message(dinfo), bag_ns)
        n_color += 1
        n_depth += 1
        if n_color % 50 == 0:
            print(f"  converted frames: {n_color}", flush=True)

    pipeline.stop()
    dt = time.time() - t0
    print(f"Wrote: {out_dir}")
    print(f"  color/depth frames: {n_color}/{n_depth} in {dt:.1f}s")
    if with_imu:
        print(f"  imu messages: {n_imu}")
    if n_color < 10 or n_depth < 10:
        raise SystemExit("Too few frames; conversion looks wrong")
    if with_imu and n_imu < 10:
        raise SystemExit("Too few IMU messages; recording may lack motion data")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("src_db3", type=Path, help="RealSense Viewer .db3 path")
    ap.add_argument("out_dir", type=Path, help="Output rosbag2 directory")
    ap.add_argument("--imu", action="store_true", help="Also write Accel+Gyro as sensor_msgs/Imu")
    args = ap.parse_args()
    convert(args.src_db3, args.out_dir, with_imu=args.imu)
    return 0


if __name__ == "__main__":
    sys.exit(main())
