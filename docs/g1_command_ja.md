# G1 操作コマンド一覧

　常用する Unitree G1 の操作コマンドを解説します．

- SSH（パスワードは `123` です．）
    ```bash
    ssh unitree@192.168.123.164
    ```
- ワンライナー起動
    ```bash
    ssh -t unitree@192.168.123.164 \
    "cd g1_ws && docker compose run --rm --name erasers_g1_bringup erasers_g1 bash -ic \
    \"ros2 launch erasers_g1_bringup bringup.launch.py\""
    ```
    ```bash
    docker compose run --rm --name erasers_g1_bringup erasers_g1 bash -ic \
    "ros2 launch erasers_g1_bringup bringup.launch.py"
    ```

- ワンライナービルド
    ```bash
    ssh -t unitree@192.168.123.164 \
    "cd g1_ws && docker compose run --rm --name colcon_build erasers_g1 bash -ic \
    \"colcon build --symlink-install --packages-up-to erasers_g1_ros\""
    ```
    ```bash
    docker compose run --rm --name colcon_build erasers_g1 bash -ic \
    "colcon build --symlink-install --packages-up-to erasers_g1_ros\"
    ```

- JTOP
    ```bash
    ssh -t unitree@192.168.123.164 jtop
    ```
---

- [🏡 README にもどる](/README_ja.md)
