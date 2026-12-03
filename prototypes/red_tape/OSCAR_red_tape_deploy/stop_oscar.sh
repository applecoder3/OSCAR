#!/usr/bin/env bash

sudo docker exec oscar-ros-lidar bash -c '
source /opt/ros/jazzy/setup.bash

timeout 3 ros2 topic pub --once \
/pico/estop std_msgs/msg/Bool "{data: true}" || true

timeout 3 ros2 topic pub --once \
/pico/arm std_msgs/msg/Bool "{data: false}" || true
'

sudo docker stop -t 5 oscar-ros-lidar
