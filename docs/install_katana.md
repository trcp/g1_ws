# katana (Development Laptop)
[日本語](install_katana_ja.md)

> [!CAUTION]
> Prerequisites:
> - Equipped with an **NVIDIA GPU**
> - **NVIDIA GPU drivers** are installed

### Build Onnxruntime

> [!CAUTION]
> - This process takes a **long time** to complete.
> - Building `onnxruntime` consumes a **significant amount of memory and CPU processes**. It is recommended to stop other processes beforehand.

1. Navigate to the `onnxruntime` directory:
    ```bash
    cd ./onnxruntime
    ```
1. Create the `onnxruntime` build environment:
    ```bash
    docker buildx build --platform=linux/amd64 -t onnxruntime:secondary --build-arg TARGET=secondary .
    ```
1. Build `onnxruntime`:
    ```bash
    docker run --rm --runtime nvidia -v ${PWD}/build:/tmp/onnxruntime/build onnxruntime:secondary
    ```
1. Copy the built `onnxruntime` files to the local directory:
    ```bash
    docker run --rm onnxruntime:secondary tar -C /tmp/onnxruntime -cf - include | tar -xf -
    ```

## Configure `katana` Docker Environment

1. Run the following command to retrieve the **Compute Capability** of the installed NVIDIA GPU:
    ```bash
    nvidia-smi --query-gpu=name,compute_cap --format=csv
    ```
    > The value obtained by multiplying the number at the end by $`10`$ is the **NVIDIA GPU Architecture Number**.
    > ```
    > NVIDIA GeForce RTX 4090, 8.9
    > ```
    > Architecture Number: $`8.9 \times 10 = 89`$

1. Edit [`compose.yaml`](/compose.yaml):<br>
    Configure the development environment by modifying the values under the `# Arch settings` section around **line 69** in `compose.yaml`.
    | Variable Name | Description |
    | :---: | :--- |
    | `WORKSPACE_TYPE` | Choose one of the following two string options:<br>- `base`: Lightweight development environment without GUI tools (`rviz2`, etc.).<br>- `desktop`: GUI-enabled environment with GUI tools installed. |
    | `CTRANSLATE_ARCH` | Set the **NVIDIA Architecture Number** determined in the previous step. |

## Build `katana` Container

> [!CAUTION]
> - This process takes a **long time** to complete.
> - Building `katana` consumes a **significant amount of memory and CPU processes**. It is recommended to stop other processes beforehand.

1. Set the user password inside the `katana` container. Setting it identical to the host user's password is recommended:
    ```bash
    export PASSWORD=<your password>
    ```
1. Build the `katana` container in the root of `g1_ws`:
    ```bash
    docker compose build katana
    ```
1. Build the ROS 2 packages inside the container:
    ```bash
    docker compose run --name colcon_build --rm katana bash -ic '
    colcon build \
      --symlink-install \
      --packages-up-to erasers_g1_ros \
      --parallel-workers 1 \
      --executor sequential \
      --cmake-args \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_BUILD_PARALLEL_LEVEL=1 \
        -DCMAKE_CXX_FLAGS="-g0 -O1 --param ggc-min-expand=20 --param ggc-min-heapsize=32768" \
        -DCMAKE_C_FLAGS="-g0 -O1 --param ggc-min-expand=20 --param ggc-min-heapsize=32768" \
        -DCMAKE_EXE_LINKER_FLAGS="-Wl,--no-keep-memory -Wl,--reduce-memory-overheads" \
        -DCMAKE_SHARED_LINKER_FLAGS="-Wl,--no-keep-memory -Wl,--reduce-memory-overheads"
    '
    ```

---

- [🏡 Back to README](/README.md)
