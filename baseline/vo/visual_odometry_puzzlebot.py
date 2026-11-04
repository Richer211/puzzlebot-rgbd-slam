# Imports for data handling and computation
import numpy as np
import cv2
import matplotlib.pyplot as plt
import time
import os
from IPython.display import clear_output

# Lucas-Kanade parameters for optical flow
lk_params = dict(winSize=(21, 21),
                maxLevel=3,
                criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))

def extract_frames(video_path, output_dir):
    """
    Extract frames from a video file
    
    Parameters:
    - video_path: Path to the video file
    - output_dir: Directory to save the extracted frames
    
    Returns:
    - frame_count: Number of frames extracted
    """
    # Open the video file
    cap = cv2.VideoCapture(video_path)
    
    if not cap.isOpened():
        print(f"Error: Could not open video file {video_path}")
        return 0
    
    # Get video properties
    total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    
    print(f"Video has {total_frames} frames at {fps} FPS")
    
    # For slow-moving robot, extract more frames but not all
    # Aim for at least 500 frames
    target_frames = 500
    step = max(1, total_frames // target_frames)
    
    print(f"Extracting every {step}th frame to get approximately {total_frames//step} frames")
    
    # Extract frames
    frame_count = 0
    for frame_idx in range(0, total_frames, step):
        # Set position and read the frame
        cap.set(cv2.CAP_PROP_POS_FRAMES, frame_idx)
        ret, frame = cap.read()
        
        if not ret:
            break
        
        # Convert to grayscale
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        # Save the frame
        frame_filename = os.path.join(output_dir, f'frame_{frame_count:06d}.png')
        cv2.imwrite(frame_filename, gray)
        
        frame_count += 1
    
    # Release the video capture
    cap.release()
    
    print(f"Extracted {frame_count} frames from {video_path}")
    return frame_count

def load_camera_params(calibration_file):
    # Pinhole camera model
    class PinholeCamera:
        def __init__(self, width, height, fx, fy, cx, cy, 
                    k1=0.0, k2=0.0, p1=0.0, p2=0.0, k3=0.0):
            self.width = width
            self.height = height
            self.fx = fx
            self.fy = fy
            self.cx = cx
            self.cy = cy
            self.distortion = (abs(k1) > 0.0000001)
            self.d = [k1, k2, p1, p2, k3]
    
    with open(calibration_file, 'r') as f:
        lines = f.readlines()
    
    # Default values
    fx, fy, cx, cy = 645.0, 645.0, 320.0, 240.0
    width, height = 640, 480
    distortion_coeffs = [0.0, 0.0, 0.0, 0.0, 0.0]
    
    # Parse camera matrix
    for i, line in enumerate(lines):
        if "Camera Matrix" in line and i+3 < len(lines):
            try:
                matrix_lines = lines[i+1:i+4]
                for j, matrix_line in enumerate(matrix_lines):
                    values = matrix_line.replace('[', '').replace(']', '').split()
                    if j == 0 and len(values) >= 3:
                        fx = float(values[0])
                        cx = float(values[2])
                    elif j == 1 and len(values) >= 3:
                        fy = float(values[1])
                        cy = float(values[2])
            except Exception as e:
                print(f"Error parsing camera matrix: {e}")
                
        # Parse distortion coefficients
        elif "Distortion Coefficients" in line and i+2 < len(lines):
            try:
                dist_lines = lines[i+1:i+3]
                values = []
                for dist_line in dist_lines:
                    dist_values = dist_line.replace('[', '').replace(']', '').split()
                    values.extend([float(v) for v in dist_values if v and v != '-'])
                
                if len(values) >= 5:
                    distortion_coeffs = values[:5]
            except Exception as e:
                print(f"Error parsing distortion coefficients: {e}")
                
        # Parse image size
        elif "Image Size" in line:
            try:
                size_parts = line.split(':')
                if len(size_parts) > 1:
                    size_str = size_parts[1].strip()
                    if 'x' in size_str:
                        width, height = map(int, size_str.split('x'))
            except Exception as e:
                print(f"Error parsing image size: {e}")
    
    # Create camera instance
    camera = PinholeCamera(
        width=width,
        height=height,
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        k1=distortion_coeffs[0],
        k2=distortion_coeffs[1],
        p1=distortion_coeffs[2] if len(distortion_coeffs) > 2 else 0.0,
        p2=distortion_coeffs[3] if len(distortion_coeffs) > 3 else 0.0,
        k3=distortion_coeffs[4] if len(distortion_coeffs) > 4 else 0.0
    )
    
    return camera


# Define a robust feature tracking function to handle format issues
def robust_featureTracking(image_ref, image_cur, px_ref, **lk_params):
    """
    Robust version of feature tracking with additional error checking
    
    Parameters:
    - image_ref: Reference image
    - image_cur: Current image
    - px_ref: Pixel coordinates in the reference image
    - lk_params: Parameters for Lucas-Kanade optical flow
    
    Returns:
    - kp1, kp2: Matched keypoints in both images
    """
    # Check if inputs are valid
    if image_ref is None or image_cur is None:
        print("Warning: Empty images provided to feature tracking")
        return np.array([]), np.array([])
        
    if px_ref is None or len(px_ref) == 0:
        print("Warning: No feature points provided for tracking")
        return np.array([]), np.array([])
    
    # Ensure px_ref is in the correct format (float32 array of shape Nx1x2)
    try:
        if not isinstance(px_ref, np.ndarray):
            px_ref = np.array(px_ref)
            
        # Ensure correct data type
        px_ref = np.float32(px_ref)
        
        # Check shape and reshape if needed
        if px_ref.ndim == 2 and px_ref.shape[1] == 2:
            # Already in correct Nx2 format, reshape to Nx1x2 for calcOpticalFlowPyrLK
            px_ref = px_ref.reshape(-1, 1, 2)
        elif px_ref.ndim == 3 and px_ref.shape[1] == 1 and px_ref.shape[2] == 2:
            # Already in correct Nx1x2 format
            pass
        else:
            print(f"Warning: Unexpected feature points shape: {px_ref.shape}, attempting to reshape")
            # Try to reshape to Nx1x2
            px_ref = px_ref.reshape(-1, 1, 2)
            
        # Track features
        kp2, st, err = cv2.calcOpticalFlowPyrLK(image_ref, image_cur, px_ref, None, **lk_params)
        
        # Handle case where no features are tracked successfully
        if st is None or len(st) == 0:
            return np.array([]), np.array([])
            
        # Reshape status to 1D
        st = st.reshape(-1)
        
        # Filter out points that could not be tracked
        good_idx = st == 1
        
        # Check if any points were tracked successfully
        if not np.any(good_idx):
            return np.array([]), np.array([])
            
        kp1 = px_ref[good_idx].reshape(-1, 2)
        kp2 = kp2[good_idx].reshape(-1, 2)
        
        return kp1, kp2
        
    except Exception as e:
        print(f"Error during feature tracking: {e}")
        return np.array([]), np.array([])


# Enhanced VisualOdometry class
class EnhancedVisualOdometry:
    """
    Enhanced class implementing monocular visual odometry
    """
    def __init__(self, cam, min_num_feature=100, max_num_viz_point=150):
        """
        Initialize the visual odometry algorithm
        
        Parameters:
        - cam: A PinholeCamera instance with calibration parameters
        - min_num_feature: Minimum number of features to track
        - max_num_viz_point: Maximum number of features to visualize
        """
        self.frame_stage = 0  # 0: first frame, 1: second frame, 2: other frames
        self.cam = cam
        self.new_frame = None
        self.last_frame = None
        self.cur_R = np.eye(3)  # Initialize with identity matrix
        self.cur_t = np.zeros((3, 1))  # Initialize with zero translation
        self.px_ref = None
        self.px_cur = None
        self.focal = cam.fx
        self.pp = (cam.cx, cam.cy)
        self.detector = cv2.FastFeatureDetector_create(threshold=20, nonmaxSuppression=True)
        self.featurez = None
        self.MinNumFeature = min_num_feature
        self.MaxNumVizPoint = max_num_viz_point
        
        # For trajectory visualization
        self.trajectory = []
        
    def processFirstFrame(self):
        """
        Process the first frame to detect initial features
        """
        # Detect features in the first frame
        keypoints = self.detector.detect(self.new_frame)
        
        # If no keypoints detected, try with lower threshold
        if len(keypoints) < self.MinNumFeature:
            self.detector = cv2.FastFeatureDetector_create(threshold=10, nonmaxSuppression=True)
            keypoints = self.detector.detect(self.new_frame)
            
        # Convert keypoints to numpy array of points
        self.px_ref = np.array([kp.pt for kp in keypoints], dtype=np.float32)
        
        # Initialize trajectory
        self.trajectory.append((0, 0, 0))
        
        # Move to next stage
        self.frame_stage = 1
        
    def processSecondFrame(self):
        """
        Process the second frame to establish initial motion
        """
        # Track features from first to second frame
        self.px_ref, self.px_cur = robust_featureTracking(self.last_frame, self.new_frame, self.px_ref)
        
        # Check if enough features were tracked
        if len(self.px_ref) < 8:
            # If not enough features, detect new ones
            keypoints = self.detector.detect(self.new_frame)
            self.px_cur = np.array([kp.pt for kp in keypoints], dtype=np.float32)
            self.px_ref = self.px_cur
            self.frame_stage = 2
            return
            
        # Find the essential matrix and recover pose
        try:
            E, mask = cv2.findEssentialMat(
                self.px_cur, self.px_ref, 
                focal=self.focal, pp=self.pp, 
                method=cv2.RANSAC, prob=0.999, threshold=1.0
            )
            
            _, R, t, mask = cv2.recoverPose(E, self.px_cur, self.px_ref, focal=self.focal, pp=self.pp)
            
            # Save the recovered pose
            self.cur_R = R
            self.cur_t = t
            
            # Add to trajectory
            x, y, z = self.cur_t.reshape(3)
            self.trajectory.append((x, y, z))
        except Exception as e:
            print(f"Error in second frame processing: {e}")
        
        # Move to default frame processing
        self.frame_stage = 2
        
        # Update reference points
        self.px_ref = self.px_cur
        
    def processFrame(self, frame_id):
        """
        Process subsequent frames for tracking
        
        Parameters:
        - frame_id: Current frame ID
        """
        # Track features from previous to current frame
        self.px_ref, self.px_cur = robust_featureTracking(self.last_frame, self.new_frame, self.px_ref)
        
        # Check if enough features were tracked
        if len(self.px_ref) < 8:
            # If not enough features, detect new ones
            keypoints = self.detector.detect(self.new_frame)
            self.px_cur = np.array([kp.pt for kp in keypoints], dtype=np.float32)
            self.px_ref = self.px_cur
            return
            
        # Find the essential matrix and recover pose
        try:
            E, mask = cv2.findEssentialMat(
                self.px_cur, self.px_ref, 
                focal=self.focal, pp=self.pp, 
                method=cv2.RANSAC, prob=0.999, threshold=1.0
            )
            
            if E is None or E.shape[0] < 3 or E.shape[1] < 3:
                print("Warning: Invalid essential matrix")
                return
                
            _, R, t, _ = cv2.recoverPose(E, self.px_cur, self.px_ref, focal=self.focal, pp=self.pp)
            
            # Use a fixed scale factor for consistent motion estimation
            scale = 0.05  # Adjust based on your robot's actual speed
            
            # Update pose
            self.cur_t = self.cur_t + scale * self.cur_R.dot(t)
            self.cur_R = R.dot(self.cur_R)
            
            # Add to trajectory
            x, y, z = self.cur_t.reshape(3)
            self.trajectory.append((x, y, z))
            
        except Exception as e:
            print(f"Error in frame processing: {e}")
            
        # If we have too few features, detect more
        if len(self.px_cur) < self.MinNumFeature:
            keypoints = self.detector.detect(self.new_frame)
            new_pts = np.array([kp.pt for kp in keypoints], dtype=np.float32)
            
            # If we already have some points, keep only new ones in different locations
            if len(self.px_cur) > 0:
                # Combine existing and new points
                self.px_cur = np.vstack([self.px_cur, new_pts])
            else:
                self.px_cur = new_pts
                
        # Update reference points
        self.px_ref = self.px_cur
        
    def updateViz(self):
        """
        Update visualization with colorful feature tracking
        """
        # Create a color image for visualization
        if self.new_frame is not None:
            self.featurez = cv2.cvtColor(self.new_frame.copy(), cv2.COLOR_GRAY2BGR)
        else:
            return
            
        # If we don't have enough features, don't visualize
        if self.px_cur is None or len(self.px_cur) == 0:
            return
            
        # Draw colorful tracks
        num_features = min(len(self.px_cur), self.MaxNumVizPoint)
        
        if len(self.px_cur) > 0:
            # Generate random indices for visualization
            idx = np.random.permutation(len(self.px_cur))[:num_features]
            
            # Generate vibrant colors for visualization
            colors = []
            for i in range(num_features):
                # Create a rainbow color pattern
                hue = int(179 * i / num_features)
                sat = 255
                val = 255
                # Convert HSV to BGR
                bgr_color = cv2.cvtColor(np.uint8([[[hue, sat, val]]]), cv2.COLOR_HSV2BGR)[0][0]
                colors.append(bgr_color.tolist())
                
            # Draw points and motion vectors
            for i, pt_idx in enumerate(idx):
                if pt_idx < len(self.px_cur):
                    pt = tuple(map(int, self.px_cur[pt_idx]))
                    
                    # Draw a colored circle at each feature point
                    color = colors[i]
                    cv2.circle(self.featurez, pt, 5, color, -1)
                    
                    # Add a small motion vector if we have previous points
                    if self.px_ref is not None and pt_idx < len(self.px_ref) and self.frame_stage == 2:
                        pt_prev = tuple(map(int, self.px_ref[pt_idx]))
                        cv2.line(self.featurez, pt, pt_prev, color, 2)
        
    def update(self, img, frame_id):
        """
        Main update function to process a new frame
        
        Parameters:
        - img: New image frame
        - frame_id: Current frame ID
        """
        if img is None:
            print("Error: Empty frame received")
            return
            
        # Save current frame
        self.new_frame = img.copy()
        
        # Process frame according to current stage
        if self.frame_stage == 0:  # First frame
            self.processFirstFrame()
        elif self.frame_stage == 1:  # Second frame
            self.processSecondFrame()
        else:  # Subsequent frames
            self.processFrame(frame_id)
        
        # Update visualization
        self.updateViz()
            
        # Store current frame as last frame for next iteration
        self.last_frame = self.new_frame


def main():
    """
    Main function to run visual odometry on the PuzzleBot video
    """
    try:
        # Define paths (repo root = ../../ from baseline/vo)
        ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
        video_path = os.path.join(ROOT, 'nvcamtest_9755_s00_00000.mp4')
        vodata_dir = os.path.join(ROOT, 'voData')
        frames_dir = os.path.join(vodata_dir, 'image_0')
        calibration_file = os.path.join(
            ROOT, 'baseline', 'calibration', 'camera_calibration.txt'
        )
        docs_vo = os.path.join(ROOT, 'docs', 'vo')
        os.makedirs(docs_vo, exist_ok=True)
        
        # Setup directories
        os.makedirs(vodata_dir, exist_ok=True)
        os.makedirs(frames_dir, exist_ok=True)
        
        # Process video frames
        frame_files = [f for f in os.listdir(frames_dir) if f.endswith('.png')]
        
        # Extract more frames from video to get a better trajectory
        if len(frame_files) < 200:  # Increase minimum frame count to 200
            print("Extracting more frames from video for better trajectory tracking...")
            if not os.path.exists(video_path):
                alternative_paths = [
                    os.path.join(ROOT, 'nvcamtest_9755_s00_00000.mp4'),
                    os.path.join(ROOT, '..', 'nvcamtest_9755_s00_00000.mp4'),
                ]
                for alt_path in alternative_paths:
                    if os.path.exists(alt_path):
                        video_path = alt_path
                        break
                        
            if os.path.exists(video_path):
                # Extract frames
                extract_frames(video_path, frames_dir)
            else:
                print(f"Video file not found at: {video_path}")
                return
        
        # Get all the frames
        frame_files = [f for f in os.listdir(frames_dir) if f.endswith('.png')]
        if len(frame_files) == 0:
            print("No frames available for processing")
            return
            
        print(f"Found {len(frame_files)} frames")
        
        # Sort frame files by number
        try:
            frame_files.sort(key=lambda x: int(''.join(filter(str.isdigit, x))))
        except:
            frame_files.sort()  # Simple alphabetical sort as fallback
        
        # Load camera parameters
        try:
            camera = load_camera_params(calibration_file)
            print(f"Loaded camera parameters: fx={camera.fx}, fy={camera.fy}, cx={camera.cx}, cy={camera.cy}")
        except Exception as e:
            print(f"Error loading camera parameters: {e}")
            return
        
        # Initialize Visual Odometry with our enhanced class
        vo = EnhancedVisualOdometry(camera)
        
        # Initialize trajectory visualization
        traj_size = 800
        trajectory_img = np.zeros((traj_size, traj_size, 3), dtype=np.uint8)
        
        # Store all positions for drawing connected path
        pixel_positions = []
        
        # Process each frame
        frame_count = len(frame_files)
        for img_id, frame_file in enumerate(frame_files):
            # Show progress less frequently
            if img_id % 50 == 0:
                print(f"Processing frame {img_id+1}/{frame_count}", end='\r')
            
            # Read the image
            img_path = os.path.join(frames_dir, frame_file)
            img = cv2.imread(img_path, 0)  # Read as grayscale
            
            if img is None:
                print(f"\nWarning: Could not read frame {img_path}, skipping")
                continue
                
            # Resize image if needed
            if img.shape[0] != camera.height or img.shape[1] != camera.width:
                img = cv2.resize(img, (camera.width, camera.height))
            
            # Update visual odometry
            vo.update(img, img_id)
            
            # Draw trajectory only after at least 3 frames
            if img_id >= 2 and len(vo.trajectory) > 2:
                # Get current position
                x, y, z = vo.trajectory[-1]
                
                # Convert to image coordinates (scale and center in image)
                draw_x = int(x * 100) + traj_size // 2
                draw_y = traj_size - (int(z * 100) + traj_size // 4)
                
                # Keep coordinates within image bounds
                draw_x = max(0, min(draw_x, traj_size - 1))
                draw_y = max(0, min(draw_y, traj_size - 1))
                
                # Store position for connected path
                pixel_positions.append((draw_x, draw_y))
                
                # Draw connected path with green lines
                if len(pixel_positions) > 1:
                    for i in range(1, len(pixel_positions)):
                        cv2.line(trajectory_img, 
                                pixel_positions[i-1], 
                                pixel_positions[i], 
                                (0, 255, 0), 2)
                
                # Display position information
                cv2.rectangle(trajectory_img, (10, 20), (600, 60), (0, 0, 0), -1)
                text = f"Coordinates: x={x:.2f}m y={y:.2f}m z={z:.2f}m"
                cv2.putText(trajectory_img, text, (20, 40), cv2.FONT_HERSHEY_PLAIN, 1, (255, 255, 255), 1, 8)
            
            # Only display occasionally to save processing time
            if img_id % 100 == 0 or img_id == frame_count - 1:
                clear_output(wait=True)
                
                # Create a figure with two subplots
                fig, axs = plt.subplots(2, 1, figsize=(12, 16))
                
                # Show feature tracking
                if vo.featurez is not None:
                    # Convert BGR to RGB for matplotlib
                    axs[0].imshow(cv2.cvtColor(vo.featurez, cv2.COLOR_BGR2RGB))
                    axs[0].set_title("Feature Tracking")
                    axs[0].axis('off')
                
                # Show trajectory
                axs[1].imshow(trajectory_img)
                axs[1].set_title("Trajectory")
                axs[1].axis('off')
                
                plt.tight_layout()
                plt.show()
    
        # Save the final trajectory
        out_traj = os.path.join(docs_vo, 'final_trajectory.png')
        cv2.imwrite(out_traj, trajectory_img)
        print(f"\nVisual odometry completed. Trajectory saved to {out_traj}")
        
    
    except Exception as e:
        import traceback
        print(f"Error: {e}")
        traceback.print_exc()

# Run the main function when executed as a script
if __name__ == "__main__":
    # Only run the main function once
    main()