#!/usr/bin/env bash

set -euo pipefail

ROOT="$HOME/OSCAR_red_tape_deploy"
TARGET="$HOME/oscar_ros/red_tape"
CONTAINER="oscar-ros-lidar"

mkdir -p "$TARGET"

cp -a "$ROOT/scripts" "$TARGET/"
cp -a "$ROOT/config" "$TARGET/"
cp -a "$ROOT/firmware" "$TARGET/"

mkdir -p "$TARGET/ros2_ws/src"

cp -a "$ROOT/ros2_ws/src/." \
    "$TARGET/ros2_ws/src/"

sudo docker start "$CONTAINER"

sudo docker exec "$CONTAINER" bash -c '
set -e

source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash


if ! /usr/bin/python3 -c "import cv2, numpy, yaml, serial, rclpy, cv_bridge" 2>/dev/null; then

    apt-get update

    apt-get install -y \
        python3-opencv \
        python3-numpy \
        python3-yaml \
        python3-serial \
        ros-jazzy-cv-bridge

fi

cd /workspace/red_tape/ros2_ws

colcon build \
    --packages-select oscar_preflight rover_navigation \
    --symlink-install

source install/setup.bash

cd /workspace/red_tape

/usr/bin/python3 -m py_compile scripts/*.py

echo "=== OSCAR INSTALLATION COMPLETE ==="
'

echo "Installation complete. Motors remain disarmed."
