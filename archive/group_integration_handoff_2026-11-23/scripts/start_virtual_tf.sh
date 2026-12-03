#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash

pids=()

cleanup() {
    trap - EXIT INT TERM
    for pid in "${pids[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
}

trap cleanup EXIT INT TERM

#Temporary map-to-odometry transform for software testing
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 \
  --roll 0 --pitch 0 --yaw 0 \
  --frame-id map \
  --child-frame-id odom &
pids+=("$!")

#Provisional LiDAR pose, not a measured mounting position
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0.15 \
  --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_link \
  --child-frame-id base_laser &
pids+=("$!")

echo "Virtual map and LiDAR transforms started."
wait
