# PuzzleBot pose export (v1)

Unity reads this file. This repository does not contain Unity or C#.

## File

`samples/rtabmap_20261130_224838_poses.txt`

Regenerate with:

```bash
python3 rgbd_slam/export/export_linked_poses.py \
  --db /path/to/rtabmap_20261130_224838.db \
  --output rgbd_slam/export/samples/rtabmap_20261130_224838_poses.txt
```

## Columns

`id stamp tx ty tz qx qy qz qw`

| Field | Meaning |
| --- | --- |
| id | RTAB-Map node id. The loop pair in this run is 183 and 21. |
| stamp | Seconds on the recording clock. Node 1 is about 0.801 s, not Unix time. |
| tx ty tz | Translation in meters, from `Node.pose`. |
| qx qy qz qw | Rotation of that same pose. |

Rows are linked nodes only (`weight >= 0`), ordered by id. This run has 70 rows. The path length along those positions is 5.14 m.

## What this pose is

`Node.pose` is the odometry pose saved by RTAB-Map, in the `camera_link` frame used for that mapping run. The first linked node is the origin (identity). These are not the poses after loop-closure optimization.

The database stores each pose as a 3×4 row-major float matrix. Translation is the last column. The script converts the 3×3 rotation to a quaternion.

On this recording the travel is mostly along +z (about 2.2 m). x stays within about -0.20 m to 0.34 m, and y within about -0.42 m to 0. Do not relabel z as up inside this file. A Y-up viewer applies that conversion itself.

## Not in v1

Wheel speeds, IMU, point clouds, and the occupancy grid are not in this file. `maps/trajectory_*.txt` is only `id map_id weight stamp` and is not this interface.
