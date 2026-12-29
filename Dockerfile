# Keep existing Humble workspaces compatible. Select Jazzy for Python 3.12.
ARG ROS_DISTRO=humble
FROM osrf/ros:${ROS_DISTRO}-desktop
ARG ROS_DISTRO

# Set environment variables
ENV DEBIAN_FRONTEND=noninteractive
ENV PYTHONUNBUFFERED=1

# Install system dependencies
RUN apt-get update && apt-get install -y \
    login passwd python3-venv \
    python3-opencv \
    python3-numpy \
    ros-${ROS_DISTRO}-cv-bridge \
    ros-${ROS_DISTRO}-image-transport \
    ros-${ROS_DISTRO}-sensor-msgs \
    ros-${ROS_DISTRO}-std-msgs \
    ros-${ROS_DISTRO}-geometry-msgs \
    ros-${ROS_DISTRO}-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

# Keep cv_bridge on the distribution OpenCV. Fetch only the two PyTorch
# wheels from their specific index and resolve their dependencies from PyPI.
COPY requirements-vision.txt /tmp/requirements-vision.txt
# Keep colcon and its setuptools version separate. Use a virtual environment for
# the model and share just the system cv2 binding that cv_bridge was built with.
RUN case "$ROS_DISTRO" in \
        humble) torch=2.14.1; index=cpu ;; \
        jazzy) torch=2.16.0; index=cpu ;; \
        *) echo "Unsupported ROS distribution: $ROS_DISTRO" >&2; exit 2 ;; \
    esac \
    && python3 -m venv /opt/segmentation \
    && model=/opt/segmentation/bin/python \
    && "$model" -m pip install --no-cache-dir --upgrade pip \
    && "$model" -m pip install --no-cache-dir --no-deps --index-url "https://download.pytorch.org/whl/$index" \
        "torch==$torch+$index" "torchvision==0.29.2+$index" \
    && "$model" -m pip install --no-cache-dir "numpy<2" -r /tmp/requirements-vision.txt \
    && "$model" -m pip check \
    && ln -s "$(python3 -c 'import cv2; print(cv2.__file__)')" \
        "$("$model" -c 'import sysconfig; print(sysconfig.get_path("platlib"))')/"

# Create workspace directory
WORKDIR /ros2_ws

# Copy package files
COPY src/ src/

# Build the workspace
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    colcon build --packages-select ros2_image_processor && \
    . /ros2_ws/install/setup.sh

# Source the workspace
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> ~/.bashrc

# Refresh the Ubuntu packages in the Humble desktop layer without changing ROS.
# Jammy keeps the Ubuntu sources in sources.list and the ROS feed in sources.list.d.
RUN if [ "$ROS_DISTRO" = humble ]; then \
        apt-get -o Dir::Etc::sourceparts=- update \
        && apt-get -o Dir::Etc::sourceparts=- upgrade -y --no-install-recommends \
        && rm -rf /var/lib/apt/lists/*; \
    fi

# The installed image_processor executable uses /usr/bin/env python3.
ENV PATH=/opt/segmentation/bin:$PATH
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && . /ros2_ws/install/setup.sh && \
    python3 -c "import cv_bridge, rclpy, torch, torchvision; from ros2_image_processor.seg import SemanticSegmentation"

CMD ["/bin/bash"]
