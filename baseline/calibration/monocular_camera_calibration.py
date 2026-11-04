# Imports for data handling and computation
import numpy as np
import glob
import os

# Imports for image processing and camera calibration
import cv2

# Imports for visualization
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# For 3D visualization
import open3d as o3d

# Paths relative to this file / repo
_CALIB_DIR = os.path.dirname(os.path.abspath(__file__))
_REPO_ROOT = os.path.abspath(os.path.join(_CALIB_DIR, '..', '..'))

# Checkerboard capture folder (place images here or change the path)
path_to_data = os.path.join(_REPO_ROOT, 'Camera_Calibration')
filenames = glob.glob(os.path.join(path_to_data, "*.jpg")) 
n_files = len(filenames)

print(f"Found {n_files} images in {path_to_data}")
print(f"First filepath: {filenames[0] if n_files > 0 else 'No files found'}")

# load files
images = []
for i_file in range(n_files):
    try:
        img = cv2.imread(filenames[i_file])
        if img is not None:
            images.append(img)
            print(f"Loaded image {i_file+1} of {n_files}")
        else:
            print(f"Failed to load image {i_file+1}: {filenames[i_file]}")
    except Exception as e:
        print(f"Error loading image {i_file+1}: {e}")

# check if there is a valid image
if len(images) == 0:
    raise ValueError("No valid images were loaded! Check your file path and image format.")

# check the first image shape
if len(images[0].shape) == 2:
    images = [np.expand_dims(image, -1) for image in images]

# create shape constants
IMG_H, IMG_W, IMG_C = images[0].shape
print(f"Image shapes are: {images[0].shape}")


# Create a new figure and calculate how many rows and columns are to be plotted
fig = plt.figure(figsize=(20, 20))
n_subplot_cols = 3
n_subplot_rows = np.ceil(n_files/n_subplot_cols).astype(np.int32)

# Loop over our captured frames, and subplot each image
for i_file in range(n_files):
    plt.subplot(n_subplot_rows, n_subplot_cols, i_file+1)
    plt.imshow(cv2.cvtColor(images[i_file], cv2.COLOR_BGR2RGB))  # Convert from BGR to RGB for display
    plt.axis('off')

plt.tight_layout()
plt.show()

# This represents the number of internal corners (not squares)
# For example, a standard 8x8 checkerboard would have 7x7 internal corners
checkerboard_pattern = (6, 9)  # Adjust these values based on your actual checkerboard

# Initialize list to store corner points
image_corners = []

# Process each image to find checkerboard corners
for i_file in range(n_files):
    # Convert to grayscale for corner detection
    image = images[i_file]
    if IMG_C == 3:
        gray_image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    else:
        gray_image = image
    
    # Detect the corners in the image
    pattern_found, image_corner = cv2.findChessboardCorners(gray_image, checkerboard_pattern)  # Locate pattern in image
    
    if pattern_found:
        # Refine the corner positions for higher accuracy
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        refined_corners = cv2.cornerSubPix(gray_image, image_corner, (11, 11), (-1, -1), criteria)
        
        # Add detected corners to our list
        image_corners.append(refined_corners)
        
        # Visualize the detected patterns
        plt.figure(figsize=(10, 8))
        plt.imshow(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
        
        # Draw and number the corners
        corners = np.squeeze(refined_corners)
        plt.scatter(corners[:, 0], corners[:, 1], s=50, c=np.arange(corners.shape[0]), cmap=plt.cm.viridis)
        
        for i_corner in range(corners.shape[0]):
            plt.text(corners[i_corner, 0], corners[i_corner, 1], f'{i_corner}')
        
        plt.title(f'Detected Corners in Image {i_file}')
        plt.axis('off')
        plt.show()
    
n_successes = len(image_corners)
print(f'Number of successfully found patterns is: {n_successes} out of {n_files}')

# Define the size of each square on the checkerboard (in real-world units, e.g., centimeters)
SQUARE_H = 1  # Height of the squares on the board
SQUARE_W = SQUARE_H  # Width of the squares (assuming square pattern)

# Create a 3D coordinate system for the checkerboard
# We set z=0 for all points since the board is planar
board = np.zeros((np.prod(checkerboard_pattern), 3), dtype=np.float32)
row_points, col_points = np.meshgrid(np.arange(0, checkerboard_pattern[0], 1), 
                                      np.arange(0, checkerboard_pattern[1], 1))

# Stack the coordinates to create our 3D board points
board[:, 0] = row_points.flatten() * SQUARE_W
board[:, 1] = col_points.flatten() * SQUARE_H
board[:, 2] = 0  # All Z values are 0 (board is planar)

# Duplicate the board coordinates for each successful detection
boards = [board for i in range(n_successes)]


# Calibrate the camera
retval, camera_matrix, distortion, r_vec, t_vec = cv2.calibrateCamera(
    boards, image_corners, (IMG_W, IMG_H), None, None
)

# Print the calibration results
print("Camera calibration completed!")
print(f"Reprojection error: {retval}")
print("\nCamera Intrinsic Matrix:")
print(camera_matrix)
print("\nDistortion Coefficients:")
print(distortion)

# Store camera intrinsic matrix
camera_intrinsic = camera_matrix

# Store camera extrinsic matrices
camera_extrinsics = {'rotation_matrix': [], 'translation_matrix': []}
for i_board in range(n_successes):
    # Convert rotation vector to rotation matrix
    R_matrix, _ = cv2.Rodrigues(r_vec[i_board])
    camera_extrinsics['rotation_matrix'].append(R_matrix)
    camera_extrinsics['translation_matrix'].append(t_vec[i_board])


# 1. Undistort an example image
example_img_idx = 0  # Choose an image to undistort
distorted_img = images[example_img_idx]
undistorted_img = cv2.undistort(distorted_img, camera_matrix, distortion)

# Display the before and after images
plt.figure(figsize=(15, 8))
plt.subplot(1, 2, 1)
plt.imshow(cv2.cvtColor(distorted_img, cv2.COLOR_BGR2RGB))
plt.title('Original Image')
plt.axis('off')

plt.subplot(1, 2, 2)
plt.imshow(cv2.cvtColor(undistorted_img, cv2.COLOR_BGR2RGB))
plt.title('Undistorted Image')
plt.axis('off')

plt.tight_layout()
plt.show()


# Create a 3D visualization using Open3D
# Create a coordinate system for visualization
def create_coordinate_frame(size=1.0):
    return o3d.geometry.TriangleMesh.create_coordinate_frame(size=size)

# Create our scene with the checkerboard at the origin
pcd = []
board_pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(board))
board_pcd.colors = o3d.utility.Vector3dVector(np.ones_like(board) * [0.8, 0.8, 0.8])
pcd.append(board_pcd)

# Add each camera position to the scene
for i_camera in range(n_successes):
    # Get rotation and translation for this camera
    R = camera_extrinsics['rotation_matrix'][i_camera]
    T = camera_extrinsics['translation_matrix'][i_camera]
    
    # Create a 4x4 transformation matrix
    cam_extrinsic = np.eye(4)
    cam_extrinsic[:3, :3] = R
    cam_extrinsic[:3, 3] = T.flatten()
    
    # Create a visualization of the camera
    camera_frame = create_coordinate_frame(size=0.5)
    camera_frame.transform(np.linalg.inv(cam_extrinsic))  # Invert to get world-to-camera transform
    
    # Add to our scene with a color based on the camera index
    color = plt.cm.viridis(i_camera / n_successes)[:3]
    pcd.append(camera_frame)

# Add coordinate frame for reference
pcd.append(create_coordinate_frame(size=1.0))

# Visualize the point cloud
o3d.visualization.draw_geometries(pcd, 
                                 zoom=0.5,
                                 front=[0, 0, -1],
                                 lookat=[0, 0, 0],
                                 up=[0, -1, 0])

# Save the calibration results
calibration_results = {
    'camera_matrix': camera_matrix,
    'distortion_coefficients': distortion,
    'image_size': (IMG_W, IMG_H)
}

npy_path = os.path.join(_CALIB_DIR, 'camera_calibration.npy')
txt_path = os.path.join(_CALIB_DIR, 'camera_calibration.txt')
np.save(npy_path, calibration_results)

with open(txt_path, 'w') as f:
    f.write(f"Camera Matrix:\n{camera_matrix}\n\n")
    f.write(f"Distortion Coefficients:\n{distortion}\n\n")
    f.write(f"Image Size: {IMG_W} x {IMG_H}\n")

print(f"Camera calibration parameters saved to:\n  {npy_path}\n  {txt_path}")
