

# gets the nvidia provided image with ubuntu 24 and pytorch
FROM nvcr.io/nvidia/pytorch:26.11-py3

# Prevent interactive prompts during package installation
ARG DEBIAN_FRONTEND=noninteractive

# creates directory inside the image if it doesnt already exist
#	sets it as the working directory for subsequent commands
#	makes it the default working directory when the conainer starts
WORKDIR /app

# Install system dependencies
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        git \
        vim \
        build-essential \
        pkg-config \
        python3-dev \
        libgl1 \
        libgl-dev \
        libglib2.0-0t64 \
        libsm6 \
        libxext6 \
        libxrender1 \
        libboost-python-dev \
        libboost-thread-dev \
        libopencv-dev \
    && rm -rf /var/lib/apt/lists/*

# Build depthai-core (C++ API, v3) and install it to /opt/depthai
#   pin a release tag instead of main once things work, for reproducible builds
ARG DEPTHAI_CORE_REF=main
RUN git clone --recursive --branch ${DEPTHAI_CORE_REF} \
        https://github.com/luxonis/depthai-core.git /tmp/depthai-core \
 && cmake -S /tmp/depthai-core -B /tmp/depthai-core/build -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_SHARED_LIBS=ON \
        -DCMAKE_INSTALL_PREFIX=/opt/depthai \
 && cmake --build /tmp/depthai-core/build --target install \
 && rm -rf /tmp/depthai-core /root/.cache/vcpkg \
 && echo /opt/depthai/lib > /etc/ld.so.conf.d/depthai.conf && ldconfig

# lets find_package(depthai) work without passing -DCMAKE_PREFIX_PATH every time
ENV CMAKE_PREFIX_PATH=/opt/depthai

# Download YOLOv5
RUN git clone --depth 1 \
    https://github.com/ultralytics/yolov5.git \
    /opt/yolov5

# Install YOLOv5 and additional Python dependencies
# Respect NVIDIA's existing package version constraints
RUN python3 -m pip install --no-cache-dir \
    --constraint /etc/pip/constraint.txt \
    --requirement /opt/yolov5/requirements.txt \
    scikit-learn \
    protobuf \
    onnx \
    pycuda \
    depthai

# ROS 2 Jazzy + what the pan_tilt_ros2 packages need (ros2_control, URDF, RViz, Tk sliders)
#   Jazzy is the ROS release for Ubuntu 24.04, which this NVIDIA image is built on.
#   Every package here exists for both amd64 (laptop) and arm64 (Orin Nano), so the same
#   Dockerfile builds natively on each machine; nothing is cross-compiled.
#   This layer sits after the slow depthai-core and pip layers so adding or changing a ROS
#   package does not rebuild them.
#   ros2-apt-source is the official package that adds the ROS apt repository + signing key
ENV ROS_DISTRO=jazzy
RUN apt-get update && apt-get install -y --no-install-recommends \
        curl ca-certificates software-properties-common \
 && add-apt-repository -y universe \
 && ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
        | grep -F '"tag_name"' | awk -F'"' '{print $4}') \
 && curl -L -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb" \
 && apt-get install -y /tmp/ros2-apt-source.deb && rm /tmp/ros2-apt-source.deb \
 && apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-ros-base \
        ros-${ROS_DISTRO}-ros2-control \
        ros-${ROS_DISTRO}-ros2-controllers \
        ros-${ROS_DISTRO}-xacro \
        ros-${ROS_DISTRO}-robot-state-publisher \
        ros-${ROS_DISTRO}-joint-state-publisher-gui \
        ros-${ROS_DISTRO}-rviz2 \
        python3-colcon-common-extensions \
        python3-rosdep \
        python3-tk \
 && rosdep init && rosdep update \
 && rm -rf /var/lib/apt/lists/*

# Fail the build early if the ROS Python packages can't be imported next to NVIDIA's pip
#   packages, or if Tk is missing for the slider GUI. Runs on whichever architecture is
#   building the image.
#   Kept on ONE line on purpose: VS Code's dev-container tool scans the Dockerfile line by
#   line, ignores the trailing-backslash continuation, and treats any line starting with
#   the word "from" as a FROM instruction (a Python "from x import y" line broke it).
RUN bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && python3 -c 'import rclpy, tkinter, sensor_msgs.msg, std_msgs.msg, controller_manager_msgs.srv; print(\"ROS Python OK\")'"

# every new shell gets ROS on its path, plus the robot workspace once it has been built
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc \
 && echo "[ -f /app/ros2_ws/install/setup.bash ] && source /app/ros2_ws/install/setup.bash" >> /root/.bashrc

# copies from working directory of build context to the image directory
#	creates new directories/parent directories as needed
COPY . .

# print confirmation 
#	command runs in temporary build container
#	stdout is forwarded to the build terminal
RUN echo "~~~~~~~~~~~~~~BUILDING~~~~~~~~~~~~~~~~~"

# Commands to run when the container starts
#	only execute when you start container (docker run)
#	
#	EXEC FORM (JSON array of strings)
# CMD ["python", "main.py"]
# 	runs "python main.py" directly as main process without launching a shell
#
#	SHELL FORM (arg string)
# CMD python main.py
#	shell becomes main process and python runs as child
# docker sends signals to the container's main process, with exec form process recieves them directly 

# Default to an interactive Bash shell
CMD ["bash"]
