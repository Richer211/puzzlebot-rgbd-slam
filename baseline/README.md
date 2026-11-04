# Monocular VO baseline (coursework)

Earlier homework / prototype code that preceded the RGB-D SLAM pipeline in [`../rgbd_slam/`](../rgbd_slam/). Kept for reference; **not** required to run the ROS 2 / RTAB-Map flow.

## Layout

| Folder | Contents |
|--------|----------|
| [`calibration/`](calibration/) | Checkerboard calibration script + saved intrinsics |
| [`vo/`](vo/) | PuzzleBot monocular VO; early KITTI-style notebook |
| [`evaluation/`](evaluation/) | Noise-robustness evaluation on KITTI |

Result plots: [`../docs/vo/`](../docs/vo/).

## How to run (optional)

From the **repository root**:

```bash
# Calibration (needs checkerboard images under Camera_Calibration/)
python3 baseline/calibration/monocular_camera_calibration.py

# PuzzleBot VO (needs voData/ frames or a source video)
python3 baseline/vo/visual_odometry_puzzlebot.py

# KITTI noise study (needs Data/ from KITTI odometry)
python3 baseline/evaluation/visual_odometry_robustness.py
```

Large datasets (`Data/`, `voData/`) and heavy notebooks with embedded outputs stay local / gitignored.
