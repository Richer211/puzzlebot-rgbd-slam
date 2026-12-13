#!/usr/bin/env python3
"""Export linked RTAB-Map odometry poses for the Unity showcase.

Reads Node.pose from an RTAB-Map database and writes one row per linked node
(weight >= 0). This file is the PuzzleBot side of the showcase interface.
It does not run SLAM and it does not depend on Unity.
"""

from __future__ import annotations

import argparse
import math
import sqlite3
import struct
from pathlib import Path


def rotation_to_quaternion(r00, r01, r02, r10, r11, r12, r20, r21, r22):
    """Convert a rotation matrix to qx, qy, qz, qw."""
    trace = r00 + r11 + r22
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (r21 - r12) / s
        qy = (r02 - r20) / s
        qz = (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = math.sqrt(1.0 + r00 - r11 - r22) * 2.0
        qw = (r21 - r12) / s
        qx = 0.25 * s
        qy = (r01 + r10) / s
        qz = (r02 + r20) / s
    elif r11 > r22:
        s = math.sqrt(1.0 + r11 - r00 - r22) * 2.0
        qw = (r02 - r20) / s
        qx = (r01 + r10) / s
        qy = 0.25 * s
        qz = (r12 + r21) / s
    else:
        s = math.sqrt(1.0 + r22 - r00 - r11) * 2.0
        qw = (r10 - r01) / s
        qx = (r02 + r20) / s
        qy = (r12 + r21) / s
        qz = 0.25 * s
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0:
        raise ValueError("rotation matrix produced a zero quaternion")
    return qx / norm, qy / norm, qz / norm, qw / norm


def decode_pose(blob: bytes):
    """Node.pose is a 3x4 row-major float32 matrix. Translation is the last column."""
    if len(blob) != 48:
        raise ValueError(f"expected 48-byte pose, got {len(blob)}")
    values = struct.unpack("<12f", blob)
    tx, ty, tz = values[3], values[7], values[11]
    quaternion = rotation_to_quaternion(
        values[0], values[1], values[2],
        values[4], values[5], values[6],
        values[8], values[9], values[10],
    )
    return (tx, ty, tz) + quaternion


def load_linked_poses(db_path: Path):
    connection = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    try:
        rows = connection.execute(
            "SELECT id, stamp, pose FROM Node WHERE weight >= 0 ORDER BY id"
        ).fetchall()
    finally:
        connection.close()
    poses = []
    for node_id, stamp, blob in rows:
        if blob is None or stamp is None:
            raise ValueError(f"node {node_id} is missing stamp or pose")
        tx, ty, tz, qx, qy, qz, qw = decode_pose(blob)
        poses.append((int(node_id), float(stamp), tx, ty, tz, qx, qy, qz, qw))
    if not poses:
        raise ValueError(f"no linked poses in {db_path}")
    return poses


def write_poses(poses, output_path: Path, source_name: str):
    output_path.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        "# puzzlebot_linked_poses_v1",
        f"# source: {source_name}",
        "# selection: Node.weight >= 0 (linked odometry poses, not optimized)",
        "# columns: id stamp tx ty tz qx qy qz qw",
        "# units: stamp seconds, translation meters, quaternion unitless",
        "# frame: RTAB-Map odometry frame of camera_link; first linked node is the origin",
        "# do not treat z as up; this recording travels mostly along +z",
    ]
    for node_id, stamp, tx, ty, tz, qx, qy, qz, qw in poses:
        lines.append(
            f"{node_id} {stamp:.9f} {tx:.9f} {ty:.9f} {tz:.9f} "
            f"{qx:.9f} {qy:.9f} {qz:.9f} {qw:.9f}"
        )
    output_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--db", required=True, type=Path, help="RTAB-Map .db path")
    parser.add_argument("--output", required=True, type=Path, help="pose text path")
    args = parser.parse_args()
    if not args.db.is_file():
        raise SystemExit(f"database not found: {args.db}")
    poses = load_linked_poses(args.db)
    write_poses(poses, args.output, args.db.name)
    print(f"Wrote {len(poses)} linked poses to {args.output}")


if __name__ == "__main__":
    main()
