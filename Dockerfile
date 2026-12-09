# Image for the pan/tilt tracker: NVIDIA PyTorch + ROS 2 Jazzy + DepthAI (OAK-D) + YOLOv5.
# Meant to build natively on both the x86 laptop and the Jetson Orin Nano (arm64) from this one
# file (laptop verified; Orin not yet).
# See README.md for how it's used. Comment-only edits here don't invalidate Docker's cache.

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
        ffmpeg \
        libeigen3-dev \
    && rm -rf /var/lib/apt/lists/*

# ROS 2 Jazzy + what the robot packages in ros2_ws need (ros2_control, URDF, RViz, Tk sliders)
#   + the OAK-D ROS driver (depthai-ros v3)
#   Jazzy is the ROS release for Ubuntu 24.04, which this NVIDIA image is built on.
#   Every package here exists for both amd64 (laptop) and arm64 (Orin Nano), so the same
#   Dockerfile builds natively on each machine; nothing is cross-compiled.
#   ros2-apt-source is the official package that adds the ROS apt repository + signing key
#
#   DepthAI (the OAK library): ros-jazzy-depthai-ros-v3 brings ros-jazzy-depthai-v3, the C++
#   DepthAI core built and released for Jazzy, version-matched to the ROS driver. It's the
#   only C++ DepthAI in the image (it replaced an earlier from-source depthai-core build in
#   /opt/depthai): two copies of the same library in one image can load the wrong one at
#   runtime. Don't add another; use this one from C++ code too.
#   It installs into /opt/ros/jazzy. In CMake: find_package(depthai_v3 CONFIG REQUIRED)
#   (ROS renamed the package from "depthai" so it can coexist with DepthAI v2).
#   Note: on Humble/Jazzy the v3 packages end in "-v3"; if apt can't find them, newer builds
#   may only be in the ROS testing repo (apt-get install ros2-testing-apt-source).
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
        ros-${ROS_DISTRO}-depthai-ros-v3 \
        python3-colcon-common-extensions \
        python3-rosdep \
        python3-tk \
 && rosdep init && rosdep update \
 && rm -rf /var/lib/apt/lists/*

# Download YOLOv5
RUN git clone --depth 1 \
    https://github.com/ultralytics/yolov5.git \
    /opt/yolov5

# Install YOLOv5 and additional Python dependencies
# Respect NVIDIA's existing package version constraints
#   the Python depthai is pinned to the same version as the C++ DepthAI from ROS above,
#   read from the installed package (e.g. "3.12.1-1noble.2026..." -> "3.12.1"), so Python
#   scripts and C++/ROS code always talk to the camera with the same library version
RUN DEPTHAI_VERSION=$(dpkg-query -W -f='${Version}' ros-${ROS_DISTRO}-depthai-v3 | cut -d- -f1) \
 && echo "pinning Python depthai to ${DEPTHAI_VERSION}" \
 && python3 -m pip install --no-cache-dir \
    --constraint /etc/pip/constraint.txt \
    --requirement /opt/yolov5/requirements.txt \
    scikit-learn \
    protobuf \
    onnx \
    pycuda \
    "depthai==${DEPTHAI_VERSION}"

# Fail the build early if the ROS Python packages or depthai can't be imported next to
#   NVIDIA's pip packages, or if Tk is missing for the slider GUI. Runs on whichever
#   architecture is building the image.
#   Kept on ONE line on purpose: VS Code's dev-container tool scans the Dockerfile line by
#   line, ignores the trailing-backslash continuation, and treats any line starting with
#   the word "from" as a FROM instruction (a Python "from x import y" line broke it).
RUN bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && python3 -c 'import rclpy, tkinter, sensor_msgs.msg, std_msgs.msg, controller_manager_msgs.srv, depthai; print(\"ROS Python OK, depthai\", depthai.__version__)'"

# every new shell gets ROS on its path, plus the robot workspace once it has been built
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc \
 && echo "[ -f /app/ros2_ws/install/setup.bash ] && source /app/ros2_ws/install/setup.bash" >> /root/.bashrc

# NVIDIA's torch is built against its own OpenMPI/UCC/UCX in /opt/hpcx. A system OpenMPI
#   (pulled in by apt packages) otherwise loads first, and "import torch" fails with
#   undefined symbols (ucs_config_doc_nop, ompi_mpi_short_float). Search NVIDIA's copies first.
ENV LD_LIBRARY_PATH=/opt/hpcx/ompi/lib:/opt/hpcx/ucc/lib:/opt/hpcx/ucx/lib:${LD_LIBRARY_PATH}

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
