# G1 Terminal Commands Reference
[日本語](g1_command_ja.md)

This document explains commonly used operation commands for the Unitree G1.

- SSH (Default password is `123`):
    ```bash
    ssh unitree@192.168.123.164
    ```
- One-liner Bringup:
    ```bash
    ssh -t unitree@192.168.123.164 \
    "cd g1_ws && docker compose run --rm --name erasers_g1_bringup erasers_g1 bash -ic \
    \"ros2 launch erasers_g1_bringup bringup.launch.py\""
    ```
    ```bash
    docker compose run --rm --name erasers_g1_bringup erasers_g1 bash -ic \
    "ros2 launch erasers_g1_bringup bringup.launch.py"
    ```

- One-liner Build:
    ```bash
    ssh -t unitree@192.168.123.164 \
    "cd g1_ws && docker compose run --rm --name colcon_build erasers_g1 bash -ic \
    \"colcon build --symlink-install --packages-up-to erasers_g1_ros\""
    ```
    ```bash
    docker compose run --rm --name colcon_build erasers_g1 bash -ic \
    "colcon build --symlink-install --packages-up-to erasers_g1_ros\"
    ```

- JTOP:
    ```bash
    ssh -t unitree@192.168.123.164 jtop
    ```
---

- [🏡 Back to README](/README.md)
