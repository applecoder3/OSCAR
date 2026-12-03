#!/usr/bin/env bash
# Read-only ROS discovery; no commands to motors or firmware.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
echo '=== ROS packages ==='
for pkg in oscar_preflight nav2_bringup slam_toolbox; do
  if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then echo "FOUND $pkg"; else echo "MISSING $pkg"; fi
done
echo '=== Serial candidates (do not assume a port) ==='
ls -l /dev/serial0 /dev/ttyAMA0 /dev/ttyUSB0 2>/dev/null || true
echo '=== ROS nodes ==='
timeout 6 ros2 node list || true
echo '=== Key topic connections ==='
for topic in /scan /odom /map /cmd_vel /pico/status; do
  echo "--- $topic"
  timeout 5 ros2 topic info "$topic" || true
done
echo '=== Nav2 lifecycle (only if running) ==='
for node in /planner_server /controller_server /bt_navigator; do
  timeout 5 ros2 lifecycle get "$node" || true
done
echo 'Read-only preflight complete. Not a motor-safety certification.'
