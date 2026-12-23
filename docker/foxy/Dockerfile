# YouLong AUV ROS 2 Foxy (Ubuntu 20.04) Development & Simulation Container
# Matches BOTH remote Xavier AGX (Foxy) and onboard Orin AGX (Foxy) natively!
#
# Uses ros:foxy-ros-base (~0.7GB) instead of foxy-desktop (~3.2GB) to save ~2.5GB
# of host disk space while installing every runtime/build dependency needed by
# workspace_auv, workspace_sim, Stonefish 1.6.0, YOLO11n (CUDA), and Workbench.

FROM ros:foxy-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all \
    __NV_PRIME_RENDER_OFFLOAD=1 \
    __GLX_VENDOR_LIBRARY_NAME=nvidia \
    PIP_NO_CACHE_DIR=1

# 1) Mirror Ubuntu 20.04 + ROS 2 Foxy apt sources for fast CN builds & bypass EOL issues
RUN sed -i 's|http://archive.ubuntu.com/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|g; s|http://security.ubuntu.com/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' /etc/apt/sources.list \
    && if [ -f /etc/apt/sources.list.d/ros2-latest.list ]; then \
         sed -i 's|http://packages.ros.org/ros2/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|g' /etc/apt/sources.list.d/ros2-latest.list; \
       fi \
    && apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git pkg-config curl ca-certificates \
        gcc-10 g++-10 \
        python3-pip python3-dev python3-colcon-common-extensions python3-rosdep \
        # Stonefish 1.6.0 build/runtime dependencies
        libsdl2-dev libfreetype6-dev libglm-dev libopengl-dev libgl1-mesa-dev \
        libglu1-mesa-dev libegl1-mesa-dev libglvnd-dev mesa-utils \
        libx11-dev libxext-dev libxcursor-dev libxi-dev libxrandr-dev \
        libasound2-dev libpulse-dev \
        # OpenCV / PCL / GL runtime
        libpcl-dev libopencv-dev libgomp1 libglib2.0-0 libsm6 libxrender1 \
        # Useful CLI tools
        iputils-ping net-tools procps vim less \
        # ROS 2 Foxy packages required by workspace_auv & workspace_sim
        ros-foxy-rmw-fastrtps-cpp \
        ros-foxy-rosidl-default-generators \
        ros-foxy-rosidl-default-runtime \
        ros-foxy-launch-ros \
        ros-foxy-ament-index-cpp \
        ros-foxy-std-srvs \
        ros-foxy-geometry-msgs \
        ros-foxy-nav-msgs \
        ros-foxy-sensor-msgs \
        ros-foxy-visualization-msgs \
        ros-foxy-pcl-conversions \
        ros-foxy-pcl-msgs \
        ros-foxy-image-transport \
        ros-foxy-cv-bridge \
        ros-foxy-tf2 \
        ros-foxy-tf2-ros \
        ros-foxy-action-msgs \
        ros-foxy-rclcpp-action \
    && update-alternatives --install /usr/bin/gcc gcc /usr/bin/gcc-10 100 \
    && update-alternatives --install /usr/bin/g++ g++ /usr/bin/g++-10 100 \
    && rm -rf /var/lib/apt/lists/*

# 2) Build & install Stonefish 1.6.0 natively against Ubuntu 20.04 glibc/ABI
#    (Requires build context to include stonefish source at build_ctx/stonefish)
COPY stonefish /tmp/stonefish_src
RUN cmake -S /tmp/stonefish_src -B /tmp/stonefish_build \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTS=OFF \
    && cmake --build /tmp/stonefish_build -j"$(nproc)" \
    && cmake --install /tmp/stonefish_build \
    && ldconfig \
    && rm -rf /tmp/stonefish_src /tmp/stonefish_build

# 3) Python dependencies (matched to Python 3.8 + CUDA GPU PyTorch + Ultralytics)
#    Use CN mirrors (Tsinghua PyPI + SJTU PyTorch wheels) for fast reliable pulls.
RUN python3 -m pip install -i https://pypi.tuna.tsinghua.edu.cn/simple \
        --upgrade "pip<24.1" "setuptools<70" wheel \
    && python3 -m pip install -i https://pypi.tuna.tsinghua.edu.cn/simple \
        "numpy>=1.21,<1.24" \
        "opencv-python-headless<4.9" \
        scipy pyyaml matplotlib requests tqdm psutil pillow pytest \
    && curl -fL --retry 3 --speed-limit 200000 --speed-time 15 --progress-bar \
        -o /tmp/torch-2.1.2+cu118-cp38-cp38-linux_x86_64.whl \
        "https://mirror.sjtu.edu.cn/pytorch-wheels/cu118/torch-2.1.2%2Bcu118-cp38-cp38-linux_x86_64.whl" \
    && curl -fL --retry 3 --speed-limit 200000 --speed-time 15 --progress-bar \
        -o /tmp/torchvision-0.16.2+cu118-cp38-cp38-linux_x86_64.whl \
        "https://mirror.sjtu.edu.cn/pytorch-wheels/cu118/torchvision-0.16.2%2Bcu118-cp38-cp38-linux_x86_64.whl" \
    && python3 -m pip install --no-cache-dir \
        /tmp/torch-2.1.2+cu118-cp38-cp38-linux_x86_64.whl \
        /tmp/torchvision-0.16.2+cu118-cp38-cp38-linux_x86_64.whl \
    && rm -f /tmp/torch-*.whl /tmp/torchvision-*.whl \
    && python3 -m pip install -i https://pypi.tuna.tsinghua.edu.cn/simple --no-deps ultralytics \
    && python3 -m pip install -i https://pypi.tuna.tsinghua.edu.cn/simple ultralytics-thop py-cpuinfo \
    && rm -rf /root/.cache

# 4) Entrypoint sets up ROS 2 Foxy + separate *_foxy colcon install overlays
COPY entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh

# Match host user UID/GID so mounted files aren't owned by root
ARG USER_UID=1000
ARG USER_GID=1000
RUN groupadd -g ${USER_GID} auv || true \
    && useradd -m -u ${USER_UID} -g ${USER_GID} -s /bin/bash auv || true \
    && usermod -aG video,render auv 2>/dev/null || true

WORKDIR /ws
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
