# Use ROS 2 Humble as base image
FROM osrf/ros:humble-desktop

# Set environment variables
ENV DEBIAN_FRONTEND=noninteractive
ENV PYTHONUNBUFFERED=1

# Install system dependencies
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-opencv \
    python3-numpy \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-sensor-msgs \
    ros-humble-std-msgs \
    ros-humble-geometry-msgs \
    ros-humble-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

# Keep the OpenCV build used by cv_bridge. Versions in requirements files
# pass directly to pip, avoiding shell redirection for comparison operators.
COPY requirements-model.txt /tmp/requirements-model.txt
RUN python3 -m pip install --no-cache-dir -r /tmp/requirements-model.txt

# Create workspace directory
WORKDIR /ros2_ws

# Copy package files
COPY src/ src/

# Build the workspace
RUN . /opt/ros/humble/setup.sh && \
    colcon build --packages-select ros2_image_processor && \
    . /ros2_ws/install/setup.sh

# Source the workspace
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> ~/.bashrc

# Set the default command
CMD ["/bin/bash"] 