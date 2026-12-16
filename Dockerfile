# General Arguments
ARG TARGET=katana
ARG OS=22.04
ARG ROS=humble
# Jetson Arguments
ARG L4T_VERSION=36.4
ARG JETSON_SOC=t234
# GPU Arguments (for katana only)
ARG USE_NVIDIA=true
ARG CUDA_VERSION=12.8
ARG CUDNN_VERSION=9
ARG GPU_ARCHTECTURE=86
# Onnxruntime Arguments
ARG ONNXRUNTIME_VERSION=1.22.1
# Voicevox Arguments
ARG VOICEVOX_VERSION=0.17.1
ARG VOICEVOX_ONNXRUNTIME_VERSION=1.23.2
ARG OPEN_JTALK_VERSION=1.11.1
ARG OPEN_JTALK_DICT_VERSION=1.11
# Voice recognition
ARG WHISPER_MODEL=faster-whisper-medium


# ==================
# Ubuntu base images
# ==================
FROM --platform=$BUILDPLATFORM gai313/ubuntu:${OS}.${BUILDARCH} AS base_download
FROM gai313/ubuntu:${OS}.${TARGETARCH} AS base_build

# ==================
# g1 base image
# ==================
FROM gai313/jetson:l4t-${L4T_VERSION}.soc-${JETSON_SOC}-runtime-pytorch AS g1_base_nvidia_is_true

# =====================
# katana base image
# =====================
FROM gai313/ros:${ROS}.amd64                                                 AS katana_base_nvidia_is_false
FROM gai313/ros:${ROS}.amd64.cuda${CUDA_VERSION}-cudnn${CUDNN_VERSION}-devel AS katana_base_nvidia_is_true

# =======================
# ONNXRUNTIME base image
# =======================
FROM gai313/onnxruntime:jetson.l4t-${L4T_VERSION}.soc-${JETSON_SOC}.${ONNXRUNTIME_VERSION}-cuda-tensorrt          AS g1_onnxruntime_nvidia_is_true
FROM gai313/onnxruntime:amd64.${ONNXRUNTIME_VERSION}                                                              AS katana_onnxruntime_nvidia_is_false
FROM gai313/onnxruntime:amd64.${ONNXRUNTIME_VERSION}-cuda${CUDA_VERSION}-cudnn${CUDNN_VERSION}-${GPU_ARCHTECTURE} AS katana_onnxruntime_nvidia_is_true
FROM ${TARGET}_onnxruntime_nvidia_is_${USE_NVIDIA} AS onnxruntime

# =======================
# CTranslate2 base image
# =======================
FROM gai313/jetson:l4t-${L4T_VERSION}.soc-${JETSON_SOC}-devel                  AS g1_ctranslate2_nvidia_is_true
FROM gai313/ubuntu:${OS}.amd64                                                 AS katana_ctranslate2_nvidia_is_false
FROM gai313/ubuntu:${OS}.amd64.cuda${CUDA_VERSION}-cudnn${CUDNN_VERSION}-devel AS katana_ctranslate2_nvidia_is_true


# ============
# g1 base
# ============
FROM g1_base_nvidia_is_${USE_NVIDIA} AS g1_base
# Hold opencv version
RUN apt-get update && apt-get install -y --allow-downgrades \
    libopencv-dev=4.5.4+dfsg-9ubuntu4 \
    && apt-mark hold libopencv-dev rsync &&\
    rm -rf /var/lib/apt/lists/*
# Install ROS2
ARG ROS
RUN export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}') &&\
    curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb" &&\
    apt-get install -y /tmp/ros2-apt-source.deb &&\
    apt-get update && apt-get upgrade -y &&\
    apt-get install -y ros-${ROS}-ros-base ros-${ROS}-rmw-fastrtps-cpp ros-${ROS}-rmw-cyclonedds-cpp ros-${ROS}-rosbag2-storage-mcap ros-dev-tools &&\
    python3 -m pip install $([ "$(. /etc/os-release && echo ${VERSION_ID%%.*})" -ge 23 ] && echo "--break-system-packages") "setuptools<80.0.0" &&\
    rosdep init && \
    rm -rf /var/lib/apt/lists/*
# Install RealSense SDK apt repo
RUN mkdir -p /etc/apt/keyrings &&\
    curl -sSf https://librealsense.realsenseai.com/Debian/librealsenseai.asc | gpg --dearmor | tee /etc/apt/keyrings/librealsenseai.gpg > /dev/null &&\
    echo "deb [signed-by=/etc/apt/keyrings/librealsenseai.gpg] https://librealsense.realsenseai.com/Debian/apt-repo $(lsb_release -cs) main" | tee /etc/apt/sources.list.d/librealsense.list &&\
    apt-get update &&\
    rm -rf /var/lib/apt/lists/*
# ROS settings
RUN echo ". /opt/ros/${ROS}/setup.bash" >> /etc/skel/.bashrc &&\
    echo ". /opt/ros/${ROS}/setup.bash" >> /root/.bashrc &&\
    echo ". ~/colcon_ws/install/setup.bash" >> /etc/skel/.bashrc &&\
    echo ". /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> /etc/skel/.bashrc &&\
    echo ". /usr/share/colcon_cd/function/colcon_cd.sh" >> /etc/skel/.bashrc &&\
    echo "export _colcon_cd_root=~/colcon_ws" >> /etc/skel/.bashrc &&\
    mkdir -p /etc/skel/colcon_ws/src
# Add user
ARG USERNAME
ARG GROUPNAME
ARG UID=1000
ARG GID=1000
ARG PASSWORD

RUN groupadd -g $GID $GROUPNAME &&\
    useradd -m -s /bin/bash -u $UID -g $GID -G sudo $USERNAME &&\
    echo $USERNAME:$PASSWORD | chpasswd
# Build Livox SDK2
USER $USERNAME
WORKDIR /home/${USERNAME}
RUN git clone https://github.com/Livox-SDK/Livox-SDK2.git
USER root
RUN cd Livox-SDK2 && mkdir build && cd build && cmake .. && make -j && make install && rm -rf /home/${USERNAME}/Livox-SDK2
# Download depends
USER $USERNAME
WORKDIR /home/${USERNAME}/colcon_ws
COPY --chown=${USERNAME}:${GROUPNAME} depends.repos depends.repos
RUN vcs import . < depends.repos
# Optimize pointcloud_to_2dmap for the ROS Humble/PCL toolchain
RUN sed -i 's/boost::make_shared<pcl::PointCloud<pcl::PointXYZ>>()/pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>()/' \
    ./thirdparty/pointcloud_to_2dmap/src/pointcloud_to_2dmap.cpp && \
    sed -i 's/${CV_INCLUDE_DIRS}/${OpenCV_INCLUDE_DIRS}/g' \
    ./thirdparty/pointcloud_to_2dmap/CMakeLists.txt
# COPY emcl2 code
COPY --chown=${USERNAME}:${GROUPNAME} assets/emcl2_node.cpp ./thirdparty/emcl2/src/emcl2_node.cpp


# ============
# katana base
# ============
FROM katana_base_nvidia_is_${USE_NVIDIA} AS katana_base

# Install RealSense SDK apt repo
USER root
RUN mkdir -p /etc/apt/keyrings &&\
    curl -sSf https://librealsense.realsenseai.com/Debian/librealsenseai.asc | gpg --dearmor | tee /etc/apt/keyrings/librealsenseai.gpg > /dev/null &&\
    echo "deb [signed-by=/etc/apt/keyrings/librealsenseai.gpg] https://librealsense.realsenseai.com/Debian/apt-repo $(lsb_release -cs) main" | tee /etc/apt/sources.list.d/librealsense.list &&\
    apt-get update &&\
    rm -rf /var/lib/apt/lists/*
# Add user
ARG USERNAME
ARG GROUPNAME
ARG UID=1000
ARG GID=1000
ARG PASSWORD

RUN groupadd -g $GID $GROUPNAME &&\
    useradd -m -s /bin/bash -u $UID -g $GID -G sudo $USERNAME &&\
    echo $USERNAME:$PASSWORD | chpasswd
# Build Livox SDK2
USER $USERNAME
WORKDIR /home/${USERNAME}
RUN git clone https://github.com/Livox-SDK/Livox-SDK2.git
USER root
RUN cd Livox-SDK2 && mkdir build && cd build && cmake .. && make -j && make install && rm -rf /home/${USERNAME}/Livox-SDK2
# Download depends
USER $USERNAME
WORKDIR /home/${USERNAME}/colcon_ws
COPY --chown=${USERNAME}:${GROUPNAME} depends.repos depends.repos
RUN vcs import . < depends.repos
# Optimize pointcloud_to_2dmap for the ROS Humble/PCL toolchain
RUN sed -i 's/boost::make_shared<pcl::PointCloud<pcl::PointXYZ>>()/pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>()/' \
    ./thirdparty/pointcloud_to_2dmap/src/pointcloud_to_2dmap.cpp && \
    sed -i 's/${CV_INCLUDE_DIRS}/${OpenCV_INCLUDE_DIRS}/g' \
    ./thirdparty/pointcloud_to_2dmap/CMakeLists.txt
# COPY emcl2 code
COPY --chown=${USERNAME}:${GROUPNAME} assets/emcl2_node.cpp ./thirdparty/emcl2/src/emcl2_node.cpp


# ====================
# Model Download
# ====================
FROM base_download AS model_download
# Download openpose weight
RUN mkdir -p /tmp/lightweight_openpose && wget -O /tmp/lightweight_openpose/lightweight_openpose.pth https://download.01.org/opencv/openvino_training_extensions/models/human_pose_estimation/checkpoint_iter_370000.pth
# Download Whisper model
ARG WHISPER_MODEL
RUN git clone https://huggingface.co/Systran/${WHISPER_MODEL} /tmp/whisper
# Download Depth Model
RUN set -eux; \
    mkdir -p /tmp/hitnet; \
    curl \
        --fail \
        --location \
        --retry 5 \
        --retry-delay 2 \
        --retry-all-errors \
        "https://s3.ap-northeast-2.wasabisys.com/pinto-model-zoo/142_HITNET/resources.tar.gz" \
        -o /tmp/hitnet_resources.tar.gz; \
    tar \
        -xzf /tmp/hitnet_resources.tar.gz \
        -C /tmp/hitnet; \
    rm -f /tmp/hitnet_resources.tar.gz
# Download YOLO26 Models (Pose & Seg)
RUN set -eux; \
    for MODEL in yolo26l-pose.pt yolo26l-seg.pt; do \
        echo "Downloading ${MODEL}..."; \
        curl \
            --fail \
            --location \
            --show-error \
            --silent \
            --retry 5 \
            --retry-delay 2 \
            --retry-all-errors \
            --connect-timeout 30 \
            "https://huggingface.co/Ultralytics/YOLO26/resolve/main/${MODEL}" \
            --output "/tmp/${MODEL}"; \
        test -s "/tmp/${MODEL}"; \
    done; \
    ls -lh /tmp/yolo26*.pt
# set depends
WORKDIR /tmp/ws
COPY src ./src
RUN mkdir -p /out && find src -name "package.xml" -exec cp --parents {} /out/ \;


# ====================
# Voicevox Wheel Build
# ====================
FROM base_build AS voicevox_wheel_build
ARG VOICEVOX_VERSION

# install build dependencies
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        pkg-config \
        libssl-dev \
        ca-certificates \
        curl \
        git \
        python3-dev \
        python3-pip && \
    rm -rf /var/lib/apt/lists/*
# install Rust
RUN curl --proto '=https' --tlsv1.2 -sSf \
    https://sh.rustup.rs | sh -s -- -y

ENV CARGO_HOME=/root/.cargo
ENV RUSTUP_HOME=/root/.rustup
ENV PATH="/root/.cargo/bin:${PATH}"

# install Python packages
RUN pip install --upgrade pip &&\
    pip install \
    "poetry>=2" \
    "maturin==1.10.2"
# clone voicevox
RUN git clone \
    --branch "${VOICEVOX_VERSION}" \
    --depth 1 \
    https://github.com/VOICEVOX/voicevox_core.git
WORKDIR /voicevox_core
# set version
RUN cargo install cargo-edit \
    --version '^0.11' \
    --locked &&\
    cargo set-version "${VOICEVOX_VERSION}" \
    --exclude voicevox_core_python_api \
    --exclude xtask &&\
    sed -i \
    "s/version = \"0\.0\.0\"/version = \"${VOICEVOX_VERSION}\"/" \
    crates/voicevox_core_python_api/pyproject.toml
# install wheel
RUN rm -rf target/wheels &&\
    cd crates/voicevox_core_python_api &&\
    poetry install --with dev &&\
    cd ../../ &&\
    maturin build \
    --manifest-path crates/voicevox_core_python_api/Cargo.toml \
    --release \
    --locked


# =====================
# Voicevox VVM Download
# =====================
FROM base_download AS voicevox_vvm_download
ARG VOICEVOX_VERSION

# install build dependencies
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ca-certificates \
        curl \
        git &&\
    rm -rf /var/lib/apt/lists/*
RUN set -eux; \
    mkdir -p /vvm; \
    VVM_BASE_URL="https://github.com/VOICEVOX/voicevox_vvm/releases/download/${VOICEVOX_VERSION}"; \
    \
    for ID in $(seq 0 21); do \
        FILE="${ID}.vvm"; \
        echo "============================================================"; \
        echo "Downloading ${FILE}"; \
        echo "============================================================"; \
        \
        curl \
            --fail \
            --location \
            --show-error \
            --silent \
            --retry 5 \
            --retry-delay 3 \
            --retry-all-errors \
            --connect-timeout 30 \
            "${VVM_BASE_URL}/${FILE}" \
            --output "/vvm/${FILE}"; \
    done
RUN set -eux; \
    VVM_BASE_URL="https://github.com/VOICEVOX/voicevox_vvm/releases/download/${VOICEVOX_VERSION}"; \
    \
    curl \
        --fail \
        --location \
        --show-error \
        --silent \
        --retry 5 \
        --retry-delay 3 \
        --retry-all-errors \
        "${VVM_BASE_URL}/TERMS.txt" \
        --output "/vvm/TERMS.txt"; \
    \
    curl \
        --fail \
        --location \
        --show-error \
        --silent \
        --retry 5 \
        --retry-delay 3 \
        --retry-all-errors \
        "${VVM_BASE_URL}/README.txt" \
        --output "/vvm/README.txt"
RUN set -eux; \
    for ID in $(seq 0 21); do \
        FILE="/vvm/${ID}.vvm"; \
        \
        if [ ! -s "${FILE}" ]; then \
            echo "ERROR: VVM file is missing or empty: ${FILE}" >&2; \
            exit 1; \
        fi; \
    done; \
    \
    echo "All VOICEVOX VVM files were downloaded successfully."; \
    ls -lh "/vvm"


# =============================
# Voicevox OnnxRuntime Download
# =============================
FROM base_download AS voicevox_onnxruntime

# install download / extract dependencies
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ca-certificates \
        curl \
        tar \
        gzip && \
    rm -rf /var/lib/apt/lists/*
ARG TARGETARCH
ARG VOICEVOX_ONNXRUNTIME_VERSION
ARG OPEN_JTALK_VERSION
ARG OPEN_JTALK_DICT_VERSION
RUN set -eux; \
    mkdir -p /onnxruntime; \
    \
    case "${TARGETARCH}" in \
        amd64) \
            ORT_ARCH="x64"; \
            ;; \
        arm64) \
            ORT_ARCH="arm64"; \
            ;; \
        *) \
            echo "ERROR: Unsupported architecture for VOICEVOX ONNX Runtime: ${TARGETARCH}" >&2; \
            exit 1; \
            ;; \
    esac; \
    \
    ORT_FILE="voicevox_onnxruntime-linux-${ORT_ARCH}-${VOICEVOX_ONNXRUNTIME_VERSION}.tgz"; \
    ORT_URL="https://github.com/VOICEVOX/onnxruntime-builder/releases/download/voicevox_onnxruntime-${VOICEVOX_ONNXRUNTIME_VERSION}/${ORT_FILE}"; \
    \
    echo "============================================================"; \
    echo "Downloading VOICEVOX ONNX Runtime ${VOICEVOX_ONNXRUNTIME_VERSION}"; \
    echo "Architecture : ${TARGETARCH}"; \
    echo "ORT arch     : ${ORT_ARCH}"; \
    echo "${ORT_URL}"; \
    echo "============================================================"; \
    \
    curl \
        --fail \
        --location \
        --show-error \
        --silent \
        --retry 5 \
        --retry-delay 3 \
        --retry-all-errors \
        --connect-timeout 30 \
        "${ORT_URL}" \
        --output "/tmp/${ORT_FILE}"; \
    \
    tar \
        --extract \
        --gzip \
        --file "/tmp/${ORT_FILE}" \
        --directory /onnxruntime \
        --strip-components=1; \
    \
    rm -f "/tmp/${ORT_FILE}"; \
    \
    test -s \
        "/onnxruntime/lib/libvoicevox_onnxruntime.so.${VOICEVOX_ONNXRUNTIME_VERSION}"; \
    \
    echo "VOICEVOX ONNX Runtime successfully installed."; \
    find /onnxruntime -maxdepth 2 -type f -o -type l

RUN set -eux; \
    mkdir -p /dict; \
    \
    DICT_FILE="open_jtalk_dic_utf_8-${OPEN_JTALK_DICT_VERSION}.tar.gz"; \
    DICT_URL="https://github.com/r9y9/open_jtalk/releases/download/v${OPEN_JTALK_VERSION}/${DICT_FILE}"; \
    \
    echo "============================================================"; \
    echo "Downloading Open JTalk dictionary ${OPEN_JTALK_DICT_VERSION}"; \
    echo "${DICT_URL}"; \
    echo "============================================================"; \
    \
    curl \
        --fail \
        --location \
        --show-error \
        --silent \
        --retry 5 \
        --retry-delay 3 \
        --retry-all-errors \
        --connect-timeout 30 \
        "${DICT_URL}" \
        --output "/tmp/${DICT_FILE}"; \
    \
    tar \
        --extract \
        --gzip \
        --file "/tmp/${DICT_FILE}" \
        --directory /dict; \
    \
    rm -f "/tmp/${DICT_FILE}"; \
    \
    test -s \
        "/dict/open_jtalk_dic_utf_8-${OPEN_JTALK_DICT_VERSION}/char.bin"; \
    test -s \
        "/dict/open_jtalk_dic_utf_8-${OPEN_JTALK_DICT_VERSION}/sys.dic"; \
    \
    echo "Open JTalk dictionary successfully installed."; \
    ls -lh \
        "/dict/open_jtalk_dic_utf_8-${OPEN_JTALK_DICT_VERSION}/"


# =================
# CTranslate2 Build
# =================
FROM ${TARGET}_ctranslate2_nvidia_is_${USE_NVIDIA} AS ctranslate2
ARG TARGET
ARG GPU_ARCHTECTURE=86
# get latest cmake repositories
RUN wget -O - https://apt.kitware.com/keys/kitware-archive-latest.asc 2>/dev/null | gpg --dearmor - | tee /usr/share/keyrings/kitware-archive-keyring.gpg >/dev/null &&\
    echo "deb [signed-by=/usr/share/keyrings/kitware-archive-keyring.gpg] https://apt.kitware.com/ubuntu/ $(. /etc/os-release && echo $VERSION_CODENAME) main" | tee /etc/apt/sources.list.d/kitware.list >/dev/null
# install build tools
RUN apt-get update &&\
    apt-get install -y \
        cmake \
        libprotobuf-dev protobuf-compiler \
        libcurl4-openssl-dev \
        libssl-dev \
        zlib1g-dev \
        python3-dev python3-pip python3-setuptools \
        build-essential \
    &&\
    rm -rf /var/lib/apt/lists/*
RUN git clone --recursive https://github.com/OpenNMT/CTranslate2.git
WORKDIR CTranslate2
RUN set -eux; \
    CMAKE_FLAGS="-DWITH_MKL=OFF -DOPENMP_RUNTIME=NONE -DCMAKE_POLICY_VERSION_MINIMUM=3.5"; \
    if [ -d /usr/local/cuda ]; then \
        echo "CUDA directory detected; forcing CUDA and cuDNN support for CTranslate2."; \
        if [ "${TARGET}" = "g1" ]; then \
            CT2_CUDA_ARCH="87"; \
        else \
            CT2_CUDA_ARCH="${GPU_ARCHTECTURE}"; \
        fi; \
        CMAKE_FLAGS="${CMAKE_FLAGS} -DWITH_CUDA=ON -DWITH_CUDNN=ON -DCMAKE_CUDA_ARCHITECTURES=${CT2_CUDA_ARCH}"; \
    else \
        echo "CUDA not detected; building CPU-only CTranslate2."; \
        CMAKE_FLAGS="${CMAKE_FLAGS} -DWITH_CUDA=OFF -DWITH_CUDNN=OFF"; \
    fi; \
    cmake -Bbuild_folder ${CMAKE_FLAGS}; \
    cmake --build build_folder --parallel $(nproc)
RUN cd build_folder && make install
RUN pip3 install -r python/install_requirements.txt &&\
    cd python && CTRANSLATE2_ROOT=/usr/local python3 setup.py bdist_wheel


# ==========
# GLIM build
# ==========
FROM ${TARGET}_ctranslate2_nvidia_is_${USE_NVIDIA} AS glim
ARG TARGET
ARG ROS
ARG GPU_ARCHTECTURE=86
USER root

# Install ROS2 base for GLIM build if not present
RUN apt-get update && apt-get install -y --no-install-recommends curl gnupg lsb-release && \
    export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}') && \
    curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb" && \
    apt-get install -y /tmp/ros2-apt-source.deb && \
    rm -f /tmp/ros2-apt-source.deb && \
    apt-get update && apt-get install -y --no-install-recommends \
    --allow-downgrades \
    ros-${ROS}-ros-base \
    build-essential \
    cmake \
    git \
    libboost-all-dev \
    libeigen3-dev \
    libfmt-dev \
    libglfw3-dev \
    libglm-dev \
    libjpeg-dev \
    libmetis-dev \
    libomp-dev \
    libpng-dev \
    libspdlog-dev \
    libopencv-dev=4.5.4+dfsg-9ubuntu4 && \
    apt-mark hold libopencv-dev rsync && \
    rm -rf /var/lib/apt/lists/*

ENV CUDA_HOME=/usr/local/cuda
ENV CUDAToolkit_ROOT=/usr/local/cuda
ENV PATH=/usr/local/cuda/bin:${PATH}
ENV LD_LIBRARY_PATH=/usr/local/cuda/lib64:/usr/local/cuda/targets/aarch64-linux/lib:${LD_LIBRARY_PATH}

WORKDIR /tmp/glim_build
# GTSAM
RUN git clone --branch 4.3a0 --depth 1 https://github.com/borglab/gtsam.git gtsam && \
    cmake -S gtsam -B gtsam/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
        -DGTSAM_BUILD_TESTS=OFF \
        -DGTSAM_WITH_TBB=OFF \
        -DGTSAM_USE_SYSTEM_EIGEN=ON \
        -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF && \
    cmake --build gtsam/build -j$(nproc) && \
    cmake --install gtsam/build && \
    rm -rf gtsam
# iridescence
RUN git clone --recursive --depth 1 https://github.com/koide3/iridescence.git && \
    cmake -S iridescence -B iridescence/build \
        -DCMAKE_BUILD_TYPE=Release && \
    cmake --build iridescence/build -j$(nproc) && \
    cmake --install iridescence/build && \
    rm -rf iridescence
# gtsam_points
RUN set -eux; \
    if [ "${TARGET}" = "g1" ]; then \
        GLIM_CUDA_ARCH="87"; \
    else \
        GLIM_CUDA_ARCH="${GPU_ARCHTECTURE}"; \
    fi; \
    if [ -d /usr/local/cuda ]; then \
        CUDA_OPTS="-DBUILD_WITH_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=${GLIM_CUDA_ARCH} -DCUDAToolkit_ROOT=/usr/local/cuda"; \
    else \
        CUDA_OPTS="-DBUILD_WITH_CUDA=OFF"; \
    fi; \
    git clone --depth 1 https://github.com/koide3/gtsam_points.git && \
    cmake -S gtsam_points -B gtsam_points/build \
        -DCMAKE_BUILD_TYPE=Release \
        ${CUDA_OPTS} \
        -DBUILD_WITH_MARCH_NATIVE=OFF && \
    cmake --build gtsam_points/build -j$(nproc) && \
    cmake --install gtsam_points/build && \
    rm -rf gtsam_points
# glim standalone core
RUN set -eux; \
    if [ "${TARGET}" = "g1" ]; then \
        GLIM_CUDA_ARCH="87"; \
    else \
        GLIM_CUDA_ARCH="${GPU_ARCHTECTURE}"; \
    fi; \
    if [ -d /usr/local/cuda ]; then \
        CUDA_OPTS="-DBUILD_WITH_CUDA=ON -DBUILD_WITH_VIEWER=ON -DCMAKE_CUDA_ARCHITECTURES=${GLIM_CUDA_ARCH} -DCUDAToolkit_ROOT=/usr/local/cuda"; \
    else \
        CUDA_OPTS="-DBUILD_WITH_CUDA=OFF -DBUILD_WITH_VIEWER=ON"; \
    fi; \
    set +u && . /opt/ros/${ROS}/setup.bash && set -u && \
    git clone --depth 1 https://github.com/koide3/glim.git && \
    cmake -S glim -B glim/build \
        -DCMAKE_BUILD_TYPE=Release \
        ${CUDA_OPTS} \
        -DBUILD_WITH_MARCH_NATIVE=OFF && \
    cmake --build glim/build -j$(nproc) && \
    cmake --install glim/build && \
    rm -rf glim /tmp/glim_build


# =========================
# eR@sers G1 Workspace base
# =========================
FROM ${TARGET}_base AS base
# resolve depends
ARG ROS
USER $USERNAME
COPY --from=model_download /out/src ./src
USER root
RUN . /opt/ros/${ROS}/setup.bash &&\
    apt-get update &&\
    rosdep update --rosdistro=$ROS_DISTRO &&\
    rosdep install -y -i --from-path . \
        --skip-keys pointcloud_to_2dmap \
        --skip-keys glim \
        --skip-keys glim_ros \
        --skip-keys rviz2 \
        --skip-keys joint_state_publisher_gui \
        --skip-keys unitree_sdk2 \
        --skip-keys unitree_ros2 &&\
    rm -rf /var/lib/apt/lists/*
# Copy VOICEVOX wheel, VVM models, ONNX Runtime, and Open JTalk dictionary
USER root
COPY --from=voicevox_wheel_build      /voicevox_core/target/wheels/*.whl /tmp/voicevox/
COPY --from=voicevox_vvm_download     /vvm/                              /opt/voicevox/vvm/
COPY --from=voicevox_onnxruntime      /onnxruntime/                      /opt/voicevox/onnxruntime/
COPY --from=voicevox_onnxruntime      /dict/                             /opt/voicevox/dict/
# COPY materials
USER $USERNAME
COPY ./requirements.txt               ./requirements.txt
COPY --from=ctranslate2               /usr/local/lib/libctranslate2* /usr/local/lib/
COPY --from=ctranslate2               /usr/local/include/ctranslate2/ /usr/local/include/ctranslate2/
COPY --from=ctranslate2               /CTranslate2/python /tmp/ctranslate2/python
COPY --from=model_download            /tmp/hitnet /tmp/hitnet
COPY --from=model_download            /tmp/whisper /tmp/whisper
COPY --from=model_download            /tmp/lightweight_openpose/lightweight_openpose.pth /tmp/lightweight_openpose/lightweight_openpose.pth
COPY --from=model_download            /tmp/yolo26l-pose.pt /tmp/yolo26l-pose.pt
COPY --from=model_download            /tmp/yolo26l-seg.pt /tmp/yolo26l-seg.pt
COPY --from=onnxruntime               /tmp/onnxruntime/build/Linux/Release/libonnxruntime*.so* /usr/local/lib/
COPY --from=onnxruntime               /tmp/onnxruntime/include/onnxruntime /usr/local/include/onnxruntime
COPY --from=onnxruntime               /tmp/onnxruntime/build /tmp/onnxruntime
# GLIM artifacts (GTSAM, iridescence, gtsam_points, GLIM core & plugins)
COPY --from=glim /usr/local/lib/ /usr/local/lib/
COPY --from=glim /usr/local/include/ /usr/local/include/
COPY --from=glim /usr/local/share/glim /usr/local/share/glim
COPY --from=glim /usr/local/share/iridescence /usr/local/share/iridescence 
# Register VOICEVOX ONNX Runtime shared libraries, install voicevox_core wheel, and update ldconfig
USER root
RUN chmod -R a+rX /opt/voicevox && \
    echo "/opt/voicevox/onnxruntime/lib" > /etc/ld.so.conf.d/voicevox.conf && \
    ldconfig && \
    pip3 install --no-cache-dir /tmp/voicevox/*.whl && \
    rm -rf /tmp/voicevox && \
    for rc in /etc/skel/.bashrc /home/${USERNAME}/.bashrc; do \
        [ -f "$rc" ] || continue; \
        sed -i 's|^\. ~/ros2_ws/install/setup\.bash$|[ -f ~/colcon_ws/install/setup.bash ] \&\& . ~/colcon_ws/install/setup.bash|' "$rc"; \
        sed -i 's|^\. ~/colcon_ws/install/setup\.bash$|[ -f ~/colcon_ws/install/setup.bash ] \&\& . ~/colcon_ws/install/setup.bash|' "$rc"; \
        grep -qF '~/colcon_ws/install/setup.bash' "$rc" || echo '[ -f ~/colcon_ws/install/setup.bash ] && . ~/colcon_ws/install/setup.bash' >> "$rc"; \
    done
ENV VOICEVOX_VVM_DIR=/opt/voicevox/vvm
ENV VOICEVOX_ONNXRUNTIME_DIR=/opt/voicevox/onnxruntime
ENV VOICEVOX_DICT_DIR=/opt/voicevox/dict
ENV CUDA_HOME=/usr/local/cuda
ENV CUDAToolkit_ROOT=/usr/local/cuda
ENV PATH=/usr/local/cuda/bin:${PATH}
ENV LD_LIBRARY_PATH=/opt/voicevox/onnxruntime/lib:/usr/local/cuda/lib64:/usr/local/cuda/targets/aarch64-linux/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}
# Install requirements Python packages
USER $USERNAME
RUN pip install -r requirements.txt &&\
    pip uninstall -y onnxruntime && \
    pip install --force-reinstall --no-deps /tmp/onnxruntime/Linux/Release/dist/*.whl && \
    pip install --force-reinstall --no-deps /tmp/ctranslate2/python/dist/*.whl
CMD ["/bin/bash"]


# ============================
# eR@sers G1 Workspace desktop
# ============================
FROM base AS desktop
# resolve depends
ARG ROS
USER $USERNAME
COPY --from=model_download /out/src ./src
USER root
RUN . /opt/ros/${ROS}/setup.bash &&\
    apt-get update &&\
    rosdep update --rosdistro=$ROS_DISTRO &&\
    rosdep install -y -i --from-path . \
        --skip-keys pointcloud_to_2dmap \
        --skip-keys glim \
        --skip-keys glim_ros \
        --skip-keys unitree_sdk2 \
        --skip-keys unitree_ros2 &&\
    rm -rf /var/lib/apt/lists/*
USER $USERNAME
CMD ["/bin/bash"]
