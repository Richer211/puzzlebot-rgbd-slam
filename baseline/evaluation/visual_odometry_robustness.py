import os
from pathlib import Path

# Repo root (../../ from baseline/evaluation)
_REPO_ROOT = Path(__file__).resolve().parents[2]
_ROOT_ = str(_REPO_ROOT) + os.sep
_DOCS_VO = _REPO_ROOT / 'docs' / 'vo'
_DOCS_VO.mkdir(parents=True, exist_ok=True)

import numpy as np
import cv2
import matplotlib.pyplot as plt
import time
from IPython.display import clear_output
from tqdm import tqdm

# Frame stage constants
STAGE_FIRST_FRAME = 0
STAGE_SECOND_FRAME = 1
STAGE_DEFAULT_FRAME = 2

# Parameters for Lucas-Kanade optical flow
lk_params = dict(
    winSize=(21, 21),
    criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01)
)

def featureTracking(image_ref, image_cur, px_ref):
    """
    Track features from reference image to current image using Lucas-Kanade optical flow
    
    Args:
        image_ref: Reference image
        image_cur: Current image
        px_ref: Pixel coordinates of features in the reference image
        
    Returns:
        kp1, kp2: Matched feature points in reference and current image
    """
    # Calculate optical flow using Lucas-Kanade method
    kp2, st, err = cv2.calcOpticalFlowPyrLK(image_ref, image_cur, px_ref, None, **lk_params)
    
    # Filter only valid points
    st = st.reshape(st.shape[0])
    kp1 = px_ref[st == 1]
    kp2 = kp2[st == 1]
    
    return kp1, kp2


class PinholeCamera:
    """
    Pinhole camera model with intrinsic parameters and distortion coefficients
    """
    def __init__(self, width, height, fx, fy, cx, cy, 
                 k1=0.0, k2=0.0, p1=0.0, p2=0.0, k3=0.0):
        """
        Initialize camera parameters
        
        Args:
            width, height: Image dimensions
            fx, fy: Focal lengths
            cx, cy: Principal point coordinates
            k1, k2, p1, p2, k3: Distortion coefficients
        """
        self.width = width
        self.height = height
        self.fx = fx
        self.fy = fy
        self.cx = cx
        self.cy = cy
        self.distortion = (abs(k1) > 0.0000001)
        self.d = [k1, k2, p1, p2, k3]


class VisualOdometry:
    """
    Visual Odometry implementation that estimates camera motion from image sequence
    """
    def __init__(self, cam, annotations, kMinNumFeature=1500, kMaxNumVizPoint=1500):
        """
        Initialize Visual Odometry
        
        Args:
            cam: Camera object with intrinsic parameters
            annotations: Path to ground truth trajectory file
            kMinNumFeature: Minimum number of features to track
            kMaxNumVizPoint: Maximum number of points to visualize
        """
        self.frame_stage = 0
        self.cam = cam
        self.new_frame = None
        self.last_frame = None
        self.cur_R = None
        self.cur_t = None
        self.px_ref = None
        self.px_cur = None
        self.focal = cam.fx
        self.pp = (cam.cx, cam.cy)
        self.trueX, self.trueY, self.trueZ = 0, 0, 0
        self.detector = cv2.FastFeatureDetector_create(threshold=25, nonmaxSuppression=True)
        self.feaviz = None
        self.kMinNumFeature = kMinNumFeature
        self.kMaxNumVizPoint = kMaxNumVizPoint
        
        # Load ground truth annotations
        with open(annotations) as f:
            self.annotations = f.readlines()
    
    def getAbsoluteScale(self, frame_id):
        """
        Get scale factor from ground truth for monocular VO
        Specialized for KITTI odometry dataset
        
        Args:
            frame_id: Current frame ID
            
        Returns:
            Scale factor based on ground truth motion
        """
        # Get previous position from ground truth
        ss = self.annotations[frame_id-1].strip().split()
        x_prev = float(ss[3])
        y_prev = float(ss[7])
        z_prev = float(ss[11])
        
        # Get current position from ground truth
        ss = self.annotations[frame_id].strip().split()
        x = float(ss[3])
        y = float(ss[7])
        z = float(ss[11])
        
        # Save current ground truth position
        self.trueX, self.trueY, self.trueZ = x, y, z
        
        # Calculate scale as Euclidean distance between consecutive positions
        return np.sqrt((x - x_prev)*(x - x_prev) + (y - y_prev)*(y - y_prev) + (z - z_prev)*(z - z_prev))
    
    def processFirstFrame(self):
        """
        Process the first frame: detect features to track
        """
        # Detect features in the first frame
        features = self.detector.detect(self.new_frame)
        self.px_ref = np.array([x.pt for x in features], dtype=np.float32)
        self.frame_stage = STAGE_SECOND_FRAME
    
    def processSecondFrame(self):
        """
        Process the second frame: track features and initialize motion
        """
        # Track features from first to second frame
        self.px_ref, self.px_cur = featureTracking(self.last_frame, self.new_frame, self.px_ref)
        self.updateviz()
        
        # Estimate essential matrix and recover initial pose
        E, mask = cv2.findEssentialMat(
            self.px_cur, self.px_ref, 
            focal=self.focal, pp=self.pp, 
            method=cv2.RANSAC, prob=0.999, threshold=1.0
        )
        _, self.cur_R, self.cur_t, mask = cv2.recoverPose(
            E, self.px_cur, self.px_ref, 
            focal=self.focal, pp=self.pp
        )
        
        # Update stage and reference points
        self.frame_stage = STAGE_DEFAULT_FRAME
        self.px_ref = self.px_cur
    
    def processFrame(self, frame_id):
        """
        Process subsequent frames: track features, estimate motion, and update trajectory
        
        Args:
            frame_id: Current frame ID
        """
        # Track features from previous to current frame
        self.px_ref, self.px_cur = featureTracking(self.last_frame, self.new_frame, self.px_ref)
        self.updateviz()
        
        # Estimate essential matrix and recover relative pose
        E, mask = cv2.findEssentialMat(
            self.px_cur, self.px_ref, 
            focal=self.focal, pp=self.pp, 
            method=cv2.RANSAC, prob=0.999, threshold=1.0
        )
        _, R, t, mask = cv2.recoverPose(
            E, self.px_cur, self.px_ref, 
            focal=self.focal, pp=self.pp
        )
        
        # Get scale from ground truth for monocular VO
        absolute_scale = self.getAbsoluteScale(frame_id)
        
        # Update pose if scale is valid
        if absolute_scale > 0.1:
            self.cur_t = self.cur_t + absolute_scale * self.cur_R.dot(t)
            self.cur_R = R.dot(self.cur_R)
        
        # Detect new features if number falls below threshold
        if self.px_ref.shape[0] < self.kMinNumFeature:
            features = self.detector.detect(self.new_frame)
            self.px_cur = np.array([x.pt for x in features], dtype=np.float32)
            
        # Update reference points
        self.px_ref = self.px_cur
    
    def updateviz(self):
        """
        Update visualization of tracked features
        """
        mask = np.zeros_like(self.feaviz)
        
        # Randomly sample points for visualization to avoid clutter
        idx = np.random.permutation(self.px_cur.shape[0])
        
        # Generate random colors for tracks
        color = np.random.randint(0, 255, (self.px_cur.shape[0], 3))
        
        # Get current and reference points
        px_cur = self.px_cur[idx,:]
        px_ref = self.px_ref[idx,:]
        
        # Draw tracks
        for i, (new, old) in enumerate(zip(px_cur, px_ref)):
            if i >= self.kMaxNumVizPoint:
                break
                
            a, b = new.ravel()
            c, d = old.ravel()
            a, b, c, d = int(a), int(b), int(c), int(d)
            
            # Draw line between old and new position
            mask = cv2.line(mask, (a, b), (c, d), color[i].tolist(), 1)
            
            # Draw circle at feature point
            self.feaviz = cv2.circle(self.feaviz, (a, b), 3, color[i].tolist(), -1)
            
        self.feaviz = cv2.add(self.feaviz, mask)
    
    def add_gaussian_noise(self, image, mean=0, sigma=25):
        """
        Add Gaussian noise to an image
        
        Args:
            image: Input image
            mean: Mean of Gaussian distribution
            sigma: Standard deviation of Gaussian distribution
            
        Returns:
            Noisy image
        """
        # Create Gaussian noise with same shape as image
        row, col = image.shape
        gauss = np.random.normal(mean, sigma, (row, col))
        gauss = gauss.reshape(row, col)
        
        # Add noise to image and clip values to valid range
        noisy = image + gauss
        noisy = np.clip(noisy, 0, 255)
        
        return noisy.astype(np.uint8)

    def update(self, img, frame_id, noise_level=0):
        """
        Update VO with new frame, optionally adding noise
        
        Args:
            img: Input image
            frame_id: Frame ID
            noise_level: Gaussian noise standard deviation (0 for no noise)
        """
        # Verify image dimensions match camera model
        assert(img.ndim==2 and img.shape[0]==self.cam.height and img.shape[1]==self.cam.width), \
            "Frame: provided image has not the same size as the camera model or image is not grayscale"
        
        self.new_frame = img
        
        # Add Gaussian noise if specified
        if noise_level > 0:
            self.new_frame = self.add_gaussian_noise(self.new_frame.copy(), mean=0, sigma=noise_level)
            
        # Prepare visualization image
        self.feaviz = cv2.cvtColor(self.new_frame.copy(), cv2.COLOR_GRAY2RGB)
        
        # Process frame based on current stage
        if self.frame_stage == STAGE_DEFAULT_FRAME:
            self.processFrame(frame_id)
        elif self.frame_stage == STAGE_SECOND_FRAME:
            self.processSecondFrame()
        elif self.frame_stage == STAGE_FIRST_FRAME:
            self.processFirstFrame()
            
        # Save current frame as previous frame for next iteration
        self.last_frame = self.new_frame


def test_vo_robustness(noise_levels=[0, 10, 20, 30], max_frames=100):
    """
    Test Visual Odometry robustness under different noise levels
    
    Args:
        noise_levels: List of noise standard deviations to test
        max_frames: Maximum number of frames to process
        
    Returns:
        Dictionary containing trajectory data and position errors for each noise level
    """
    # Define camera parameters for KITTI dataset
    cam = PinholeCamera(1241.0, 376.0, 718.8560, 718.8560, 607.1928, 185.2157)
    
    # Dictionaries to store results
    trajectories = {}
    position_errors = {}
    
    # Process each noise level
    for noise_level in noise_levels:
        print(f"Testing noise level: {noise_level}")
        
        # Initialize Visual Odometry
        vo = VisualOdometry(cam, _ROOT_ + 'Data/00.txt')
        
        # Create trajectory image
        traj = np.zeros((600, 600, 3), dtype=np.uint8)
        
        # Store position data and errors
        x_positions = []
        y_positions = []
        z_positions = []
        errors = []
        
        # Process image sequence
        for img_id in tqdm(range(max_frames), desc=f"Noise level {noise_level}"):
            # Read image
            img = cv2.imread(_ROOT_ + f'Data/image_0/{str(img_id).zfill(6)}.png', 0)
            
            # Update VO with current image and noise
            vo.update(img, img_id, noise_level)
            
            # Record positions and visualize after initial frames
            if img_id > 2:
                x, y, z = vo.cur_t[0], vo.cur_t[1], vo.cur_t[2]
                x_positions.append(x)
                y_positions.append(y)
                z_positions.append(z)
                
                # Calculate position error compared to ground truth
                pos_error = np.sqrt((x - vo.trueX)**2 + (y - vo.trueY)**2 + (z - vo.trueZ)**2)
                errors.append(pos_error)
                
                # Draw estimated and ground truth trajectories
                draw_x, draw_y = int(x*10) + 300, 600 - int(z*10)
                true_x, true_y = int(vo.trueX*10) + 300, 600 - int(vo.trueZ*10)

                # Draw estimated trajectory (red)
                cv2.circle(traj, (draw_x, draw_y), 1, (0, 0, 255), 2)
                # Draw ground truth trajectory (green)
                cv2.circle(traj, (true_x, true_y), 1, (0, 255, 0), 2)
                
                # Show visualization every 10 frames
                if img_id % 10 == 0:
                    # Create visualization combining trajectory and feature tracks
                    viz = np.hstack([traj, cv2.resize(vo.feaviz, (600, 600))])
            
                    cv2.putText(viz, f"Noise: {noise_level}, Error: {float(pos_error):.4f}m", (20, 30), cv2.FONT_HERSHEY_PLAIN, 1, (255, 255, 255), 1)
                    # Display in notebook
                    clear_output(wait=True)
                    plt.figure(figsize=(12, 6))
                    plt.imshow(cv2.cvtColor(viz, cv2.COLOR_BGR2RGB))
                    plt.title(f"Visual Odometry - Noise Level {noise_level}")
                    plt.axis('off')
                    plt.show()
        
        # Store trajectory data
        trajectories[noise_level] = {
            'x': x_positions,
            'y': y_positions,
            'z': z_positions
        }
        
        # Store error data
        position_errors[noise_level] = np.mean(errors)
        
        # Save final trajectory image
        cv2.imwrite(str(_DOCS_VO / f'trajectory_noise_{noise_level}.png'), traj)
        
    return trajectories, position_errors

def visualize_results(trajectories, position_errors):
    """
    Visualize the results of the VO robustness evaluation
    
    Args:
        trajectories: Dictionary containing trajectory data for each noise level
        position_errors: Dictionary containing mean position error for each noise level
    """
    # 1. Error vs Noise Level Plot
    plt.figure(figsize=(10, 5))
    noise_levels = sorted(position_errors.keys())
    errors = [position_errors[nl] for nl in noise_levels]
    
    plt.plot(noise_levels, errors, 'o-', linewidth=2, markersize=8)
    plt.xlabel('Noise Level (Standard Deviation)')
    plt.ylabel('Average Position Error (m)')
    plt.title('Visual Odometry Robustness to Gaussian Noise')
    plt.grid(True)
    
    # Add error values as text
    for i, txt in enumerate(errors):
        plt.annotate(f"{txt:.4f}", (noise_levels[i], errors[i]), 
                    textcoords="offset points", xytext=(0,10), ha='center')
    
    plt.tight_layout()
    plt.savefig(str(_DOCS_VO / 'vo_noise_robustness_plot.png'), dpi=300)
    plt.show()
    
    # 2. Trajectory Comparison
    plt.figure(figsize=(10, 10))
    
    for noise_level in noise_levels:
        traj = trajectories[noise_level]
        if len(traj['z']) > 0:  # Make sure trajectory contains data
            plt.plot(traj['z'], traj['x'], label=f"Noise level {noise_level}")
    
    plt.xlabel('Z position (m)')
    plt.ylabel('X position (m)')
    plt.title('Trajectory Comparison for Different Noise Levels')
    plt.legend()
    plt.grid(True)
    plt.axis('equal')
    plt.tight_layout()
    plt.savefig(str(_DOCS_VO / 'trajectory_comparison.png'), dpi=300)
    plt.show()
    
    # 3. Print numerical results
    print("\nNoise Level vs. Average Position Error:")
    for noise_level, error in position_errors.items():
        print(f"Noise level {noise_level}: Average error = {error:.6f} m")

def main():
    """
    Main function to run the VO robustness evaluation
    """
    print("Starting Visual Odometry Robustness Evaluation")
    
    # Define noise levels to test
    noise_levels = [0, 5, 15, 25]
    
    # Test VO with different noise levels (fewer frames for demo)
    trajectories, position_errors = test_vo_robustness(noise_levels, max_frames=100)
    
    # Visualize the results
    visualize_results(trajectories, position_errors)
    
    print("Visual Odometry Robustness Evaluation completed!")

# Run the evaluation when executed
if __name__ == "__main__":
    main()
