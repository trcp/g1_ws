# G1 (Physical Robot)
[日本語](install_g1_ja.md)

As a prerequisite, connect to the physical robot via SSH using the following command:
```bash
ssh unitree@192.168.123.164
```

> [!NOTE]
> The default password is `123`.

## Build Onnxruntime

> [!CAUTION]
> - This process takes a **long time** to complete.
> - Building `onnxruntime` consumes a **significant amount of memory and CPU processes**. It is recommended to stop other processes beforehand.

1. Navigate to the `onnxruntime` directory:
    ```bash
    cd ./onnxruntime
    ```
1. Create the `onnxruntime` build environment:
    ```bash
    docker buildx build --platform=linux/arm64 -t onnxruntime:onboard .
    ```
1. Build `onnxruntime`:
    ```bash
    docker run --rm --runtime nvidia -v ${PWD}/build:/tmp/onnxruntime/build onnxruntime:onboard
    ```
1. Copy the built `onnxruntime` files to the local directory:
    ```bash
    docker run --rm onnxruntime:onboard tar -C /tmp/onnxruntime -cf - include | tar -xf -
    ```

## Build `erasers_g1` Container

> [!CAUTION]
> - This process takes a **long time** to complete.
> - Building `erasers_g1` consumes a **significant amount of memory and CPU processes**. It is recommended to stop other processes beforehand.

1. Build the `erasers_g1` container in the root of `g1_ws`:
    ```bash
    docker compose build erasers_g1
    ```
1. Build the ROS 2 packages inside the container:
    ```bash
    docker compose run --name colcon_build --rm erasers_g1 bash -ic '
    colcon build \
      --symlink-install \
      --packages-up-to erasers_g1_ros \
      --parallel-workers 1 \
      --executor sequential \
      --cmake-args \
        -DROS_EDITION="ROS2" \
        -DHUMBLE_ROS=humble \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_BUILD_PARALLEL_LEVEL=1 \
        -DCMAKE_CXX_FLAGS="-g0 -O1 --param ggc-min-expand=20 --param ggc-min-heapsize=32768" \
        -DCMAKE_C_FLAGS="-g0 -O1 --param ggc-min-expand=20 --param ggc-min-heapsize=32768" \
        -DCMAKE_EXE_LINKER_FLAGS="-Wl,--no-keep-memory -Wl,--reduce-memory-overheads" \
        -DCMAKE_SHARED_LINKER_FLAGS="-Wl,--no-keep-memory -Wl,--reduce-memory-overheads"
    '
    ```

## Launch Procedures

1. Launch [bringup.launch.py](/src/erasers_g1_bringup/launch/bringup.launch.py) inside the `erasers_g1` container from the root of `g1_ws`:
    ```bash
    docker compose run --rm \
        --name erasers_g1_bringup \
        erasers_g1 bash -ic \
        "ros2 launch erasers_g1_bringup bringup.launch.py"
    ```

---

- [🏡 Back to README](/README.md)
