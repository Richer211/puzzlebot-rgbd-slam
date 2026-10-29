# Visual Odometry Robustness Evaluation

## Overview

This Jupyter notebook implements and evaluates a monocular visual odometry (VO) algorithm under various noise conditions. The algorithm estimates camera motion by tracking features across consecutive frames and measuring how robustness is affected by different levels of Gaussian noise.

## Key Components

1. **Feature Tracking**: Implements Lucas-Kanade optical flow tracking to follow feature points between frames.
2. **Camera Model**: Uses a pinhole camera model with calibration parameters from the KITTI dataset.
3. **Visual Odometry**: Implements essential matrix estimation and pose recovery methods.
4. **Noise Simulation**: Adds controlled Gaussian noise to images to test algorithm robustness.
5. **Visualization**: Provides comprehensive visual analysis of trajectory errors and comparison plots.

## Dependencies

- Python 3.x
- NumPy
- OpenCV (cv2)
- Matplotlib
- tqdm (for progress bars)

## Dataset

The code uses the KITTI visual odometry dataset (grayscale) which includes:
- Calibrated image sequences
- Ground truth trajectory information
- More information at: https://www.cvlibs.net/datasets/kitti/eval_odometry.php

## How to Run

1. Ensure the KITTI dataset is available in the `./Data/` directory:
   - Image sequences should be in `./Data/image_0/`
   - Ground truth data should be in `./Data/00.txt`

2. Run the notebook cells sequentially to:
   - Load the dataset and camera parameters
   - Initialize the visual odometry algorithm
   - Process the image sequence with varying noise levels
   - Visualize and analyze the results

3. Key parameters that can be adjusted:
   - `noise_levels`: List of Gaussian noise standard deviations to test
   - `max_frames`: Number of frames to process

## Key Functions

- `featureTracking()`: Tracks feature points between consecutive frames using Lucas-Kanade method
- `PinholeCamera`: Class that holds camera calibration parameters
- `VisualOdometry`: Class implementing the core VO algorithm
- `add_gaussian_noise()`: Adds controlled Gaussian noise to test robustness
- `test_vo_robustness()`: Evaluates VO under different noise conditions
- `visualize_results()`: Creates comparison plots and error analysis

## Results Analysis

The notebook generates several visualizations:

1. **Feature Tracking Visualization**: Shows tracked features with color-coded motion vectors
2. **Error vs. Noise Level Plot**: Quantifies how position error increases with noise levels
3. **Trajectory Comparison**: Compares estimated trajectories across different noise levels
4. **Numerical Results**: Provides average position error metrics for each noise level

The results demonstrate how visual odometry accuracy degrades with increasing image noise, and help identify the noise tolerance threshold of the algorithm.

## Conclusion

This implementation provides a foundation for understanding visual odometry robustness in real-world conditions. The analysis shows that the algorithm maintains reasonable accuracy with moderate noise levels but degrades significantly with higher noise.
The noise level of 5 provides the best results in our tests, showing that some noise filtering might actually improve feature tracking in certain cases by reducing the impact of image quantization.






# Monocular Camera Calibration

## Overview

This Python script implements camera calibration for a monocular RGB camera using a checkerboard pattern. Camera calibration is a crucial first step for Visual Odometry (VO) implementation as it determines the intrinsic parameters of the camera, which are essential for accurate 3D reconstruction from 2D images.

## Key Components

1. **Image Loading and Processing**: Loads a series of checkerboard images taken from different angles.
2. **Checkerboard Detection**: Automatically detects checkerboard corners in the loaded images.
3. **Camera Matrix Estimation**: Uses OpenCV's calibration functions to calculate:
   - Camera Intrinsic Matrix (focal length, principal point)
   - Distortion Coefficients (radial and tangential distortion)
4. **Distortion Correction**: Demonstrates undistortion of images using the calculated parameters.
5. **3D Visualization**: Shows the spatial relationship between the camera and checkerboard in multiple views.
6. **Parameter Saving**: Saves calibration results in both NumPy format (for programmatic use) and text format (for human readability).

## Dependencies

- Python 3.x
- NumPy
- OpenCV (cv2)
- Matplotlib
- Open3D (for 3D visualization)

## How to Run

1. Prepare a set of checkerboard images:
   - Use a standard checkerboard pattern (the code is configured for a 6×9 internal corner pattern)
   - Take photos from different angles and distances
   - Ensure good lighting conditions
   - Place images in the '../Camera_Calibration' directory relative to the script

2. Adjust parameters if needed:
   - `checkerboard_pattern`: Set to match your checkerboard dimensions
   - `SQUARE_H` and `SQUARE_W`: Physical size of checkerboard squares (in cm or any consistent unit)

3. Run the script:
   ```
   run Monocular_Camera_Calibration.ipynb
   ```

## Output Files

The script generates two output files:

1. `camera_calibration.npy`: NumPy file containing calibration parameters in a dictionary format:
   - 'camera_matrix': 3×3 intrinsic matrix
   - 'distortion_coefficients': Distortion parameters
   - 'image_size': Original image dimensions

2. `camera_calibration.txt`: Human-readable text file with the same information.

## Visualization

During execution, the script displays several visualizations:

1. All loaded checkerboard images
2. Detected corner points for each successful calibration image
3. Before/after comparison of distortion correction
4. 3D visualization of camera positions relative to the checkerboard

## Results Interpretation

- **Reprojection Error**: Lower values indicate better calibration (typically < 1 pixel)
- **Camera Intrinsic Matrix**:
  - fx, fy: Focal lengths in x and y directions
  - cx, cy: Principal point coordinates (optical center)
- **Distortion Coefficients**:
  - k1, k2, k3: Radial distortion coefficients
  - p1, p2: Tangential distortion coefficients

## Usage in Visual Odometry

The generated calibration files will be used by the Visual Odometry algorithm to:
1. Undistort camera frames
2. Convert pixel coordinates to normalized camera coordinates
3. Decompose the Essential matrix to recover camera motion

## Troubleshooting

- If corners aren't detected properly, try adjusting lighting conditions or printing a clearer checkerboard
- If calibration accuracy is poor (high reprojection error), try collecting more images from various viewpoints
- Ensure the checkerboard pattern configuration in the code matches your physical checkerboard






# Visual Odometry on PuzzleBot

## Overview

This Python script implements monocular visual odometry for tracking a mobile robot's trajectory using video captured from its onboard camera. The algorithm tracks feature points between consecutive frames, estimates camera motion, and reconstructs the robot's path in 3D space without requiring additional sensors.

## Key Components

1. **Video Processing**: Extracts and processes frames from a video file
2. **Camera Parameter Loading**: Uses calibration data from the previous step
3. **Feature Detection and Tracking**: Uses FAST feature detection and Lucas-Kanade optical flow
4. **Motion Estimation**: Implements essential matrix estimation and pose recovery
5. **Scale Recovery**: Uses a fixed scale factor for monocular VO
6. **Trajectory Visualization**: Generates a real-time trajectory map with position coordinates
7. **Feature Visualization**: Shows tracked features with color-coded motion vectors

## Dependencies

- Python 3.x
- NumPy
- OpenCV (cv2)
- Matplotlib
- IPython (for display in notebook)

## How to Run

1. Ensure camera calibration has been completed:
   - The script requires `camera_calibration.txt` generated by the previous calibration script
   - This file contains the camera's intrinsic parameters needed for 3D reconstruction

2. Prepare the video file:
   - Place the robot video (e.g., `nvcamtest_9755_s00_00000.mp4`) in the appropriate location
   - Default location is one directory up (`../nvcamtest_9755_s00_00000.mp4`)

3. Run the script:
   ```
   run Visual_Odometry_PuzzleBot.ipynb
   ```
   
   The script will:
   - Extract frames from the video if not already done
   - Process each frame to track the robot's motion
   - Display real-time visualization of feature tracking and trajectory
   - Save the final trajectory image

## Folder Structure

When executed, the script creates:

- `voData/`: Main data directory
  - `image_0/`: Contains extracted video frames as PNG files
  - Frame files are named sequentially (e.g., `frame_000000.png`, `frame_000001.png`, etc.)
- `final_trajectory.png`: Final visualization of the robot's path

## Algorithm Details

The script implements a monocular visual odometry pipeline:

1. **Frame Extraction**: Video is processed to extract frames at regular intervals
2. **Feature Detection**: FAST algorithm detects distinctive corner points in each frame
3. **Feature Tracking**: Lucas-Kanade optical flow tracks features between consecutive frames
4. **Essential Matrix Estimation**: Computes the essential matrix using RANSAC for robustness
5. **Pose Recovery**: Decomposes the essential matrix to recover relative rotation and translation
6. **Trajectory Accumulation**: Incrementally builds the camera trajectory in 3D space
7. **Visualization**: Displays both feature tracking and trajectory mapping in real-time

## Visual Output

The script generates two main visual outputs:

1. **Feature Tracking Visualization**: Shows the current frame with colorful dots indicating tracked features, and lines showing their motion
2. **Trajectory Map**: Shows the accumulated path of the robot using green lines on a black background, with current 3D coordinates displayed

## Understanding the Trajectory Results

The resulting trajectory may appear irregular or jagged due to several factors:

- **Short Travel Distance**: The robot moves only a short distance in an indoor environment, making small errors more noticeable in the visualization
- **Slow Movement**: Very slow robot movement can lead to small frame-to-frame changes, making it difficult to accurately estimate motion
- **Indoor Environment**: Limited features and repetitive patterns in indoor scenes can challenge feature matching
- **Single Turn Path**: The robot follows a simple path with one left turn, which may not provide enough motion variety for optimal trajectory reconstruction
- **Monocular Limitations**: Without stereo vision or additional sensors, scale and drift issues are inherent to monocular VO

These characteristics explain why the trajectory appears somewhat irregular rather than smooth. For educational purposes, this demonstrates real-world challenges in visual odometry implementation.

## Troubleshooting

- If the video file is not found, the script will search in alternative locations
- If camera calibration file is missing, ensure you've run the calibration script first
- If feature tracking fails, the algorithm automatically attempts to detect new features
- Poor trajectory quality may indicate issues with:
  - Camera calibration accuracy
  - Insufficient or poorly tracked features
  - Rapid or erratic camera movement

## Output Files

- `final_trajectory.png`: Final visualization of the robot's trajectory

## Notes on Scale

Since monocular visual odometry cannot determine absolute scale, the script uses a fixed scale factor (0.05) to maintain consistent motion estimation. For more accurate scale recovery, consider:

1. Using known object dimensions in the scene
2. Incorporating additional sensors (IMU, wheel encoders)
3. Detecting ground plane for scale reference

## Performance

The script processes frames sequentially and displays updates at regular intervals to conserve processing power. The full trajectory is displayed and saved upon completion.

# See also

RGB-D SLAM Phase 1 live under [rgbd_slam/README.md](rgbd_slam/README.md).
