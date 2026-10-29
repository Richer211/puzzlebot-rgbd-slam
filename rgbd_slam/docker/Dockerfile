# ROS 2 Humble + RealSense (apt) + RTAB-Map
# Prefer linux/amd64 on Apple Silicon for Intel apt package availability.
# Live USB camera still requires Linux host/UTM; this image is for ROS tooling + offline SLAM.
FROM --platform=linux/amd64 ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=humble

RUN apt-get update && apt-get install -y --no-install-recommends \
    curl \
    ca-certificates \
    gnupg \
    udev \
    usbutils \
    v4l-utils \
    python3-pip \
    python3-numpy \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-image-transport-plugins \
    ros-humble-tf2-ros \
    ros-humble-tf2-tools \
    ros-humble-launch-ros \
    ros-humble-rosbag2 \
    ros-humble-rosbag2-storage-default-plugins \
    ros-humble-rosbag2-transport \
    ros-humble-realsense2-camera \
    ros-humble-realsense2-description \
    ros-humble-rtabmap-ros \
    ros-humble-rtabmap \
    && rm -rf /var/lib/apt/lists/*

# Optional: native librealsense utils from Intel (amd64)
RUN mkdir -p /etc/apt/keyrings \
    && curl -sSf https://librealsense.intel.com/Debian/librealsense.pgp \
       | tee /etc/apt/keyrings/librealsense.pgp > /dev/null \
    && echo "deb [signed-by=/etc/apt/keyrings/librealsense.pgp] https://librealsense.intel.com/Debian/apt-repo jammy main" \
       > /etc/apt/sources.list.d/librealsense.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends librealsense2-utils librealsense2-dev \
    && rm -rf /var/lib/apt/lists/* \
    || echo "WARN: Intel librealsense apt install skipped/failed; ROS realsense2_camera still available"

WORKDIR /ws
RUN mkdir -p /ws/rgbd_slam_data/bags /ws/rgbd_slam_data/maps /ws/rgbd_slam_data/notes \
             /ws/scripts /ws/config \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
