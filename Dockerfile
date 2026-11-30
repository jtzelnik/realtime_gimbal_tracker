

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
    && rm -rf /var/lib/apt/lists/*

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
