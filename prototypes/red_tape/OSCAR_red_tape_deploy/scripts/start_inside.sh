#!/usr/bin/env bash

set -eo pipefail

ROOT="/workspace/red_tape"
cd "$ROOT"

source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"

set -a
source config/hardware.env
set +a

export OSCAR_RESULTS="$ROOT/results/latest"

mkdir -p "$OSCAR_RESULTS/logs"

PIDS=()

start_node() {
    local name="$1"
    shift

    echo "Starting $name"

    "$@" > "$OSCAR_RESULTS/logs/$name.log" 2>&1 &
    PIDS+=("$!")
}

cleanup() {
    echo "Stopping OSCAR"

    timeout 3 ros2 topic pub --once \
        /pico/arm std_msgs/msg/Bool \
        "{data: false}" >/dev/null 2>&1 || true

    for pid in "${PIDS[@]}"; do
        kill -INT "$pid" 2>/dev/null || true
    done

    sleep 3

    for pid in "${PIDS[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
}

trap cleanup EXIT
trap 'exit 130' INT TERM

test -c "$PICO_PORT"
test -c "$LIDAR_PORT"

#Locate the installed LD19 driver
LIDAR_PACKAGE="ldlidar_stl_ros2"

LIDAR_SHARE="$(ros2 pkg prefix --share "$LIDAR_PACKAGE")"

LIDAR_LAUNCH="$(find "$LIDAR_SHARE" -type f \
    -iname '*ld19*launch.py' -print -quit)"

if [[ -z "$LIDAR_LAUNCH" ]]; then
    echo "ERROR: Installed LD19 launch file not found"
    exit 1
fi

start_node lidar \
    ros2 launch "$LIDAR_PACKAGE" "$(basename "$LIDAR_LAUNCH")"

echo "Waiting for physical LiDAR"

SCAN_FRAME="$(timeout 30 ros2 topic echo /scan \
    sensor_msgs/msg/LaserScan \
    --once --field header.frame_id \
    --qos-reliability best_effort \
    | head -n 1)"

SCAN_FRAME="${SCAN_FRAME//$'\r'/}"

if [[ -z "$SCAN_FRAME" ]]; then
    echo "ERROR: No physical LiDAR scan"
    exit 1
fi

echo "LiDAR frame: $SCAN_FRAME"

#Reuse driver-provided TF when available
if [[ "$SCAN_FRAME" != "base_link" ]]; then

    TF_OUTPUT="$(timeout 4 ros2 run tf2_ros tf2_echo \
        base_link "$SCAN_FRAME" 2>&1 || true)"

    if ! grep -q "Translation:" <<< "$TF_OUTPUT"; then

        start_node lidar_transform \
            ros2 run tf2_ros static_transform_publisher \
            --x "$LIDAR_X" \
            --y "$LIDAR_Y" \
            --z "$LIDAR_Z" \
            --roll 0 --pitch 0 --yaw 0 \
            --frame-id base_link \
            --child-frame-id "$SCAN_FRAME"

    fi
fi

start_node serial_bridge \
    ros2 run oscar_preflight serial_bridge \
    --ros-args \
    -p port:="$PICO_PORT" \
    -p enable_hardware:=true

start_node rear_odometry \
    ros2 run oscar_preflight rear_odometry \
    --ros-args \
    -p track_width_m:="$TRACK_WIDTH" \
    -p wheel_diameter_m:="$WHEEL_DIAMETER" \
    -p counts_per_rev:="$ENCODER_COUNTS"

start_node camera_transform \
    ros2 run tf2_ros static_transform_publisher \
    --x "$CAMERA_X" \
    --y "$CAMERA_Y" \
    --z "$CAMERA_Z" \
    --qx -0.5 --qy 0.5 \
    --qz -0.5 --qw 0.5 \
    --frame-id base_link \
    --child-frame-id camera_optical_frame

start_node slam \
    ros2 launch slam_toolbox online_async_launch.py \
    use_sim_time:=false \
    slam_params_file:="$ROOT/config/slam_red_tape.yaml"

start_node nav2 \
    ros2 launch nav2_bringup navigation_launch.py \
    use_sim_time:=false \
    autostart:=true \
    use_composition:=false \
    params_file:="$ROOT/config/nav2_rover.yaml"

start_node tape_mapper \
    /usr/bin/python3 scripts/red_tape_mapper.py

echo "Starting autonomous mission"

/usr/bin/python3 -u scripts/room_explorer.py \
    > "$OSCAR_RESULTS/logs/mission.log" 2>&1 &

MISSION_PID=$!
PIDS+=("$MISSION_PID")

tail -n +1 -f "$OSCAR_RESULTS/logs/mission.log" &
TAIL_PID=$!
PIDS+=("$TAIL_PID")

while kill -0 "$MISSION_PID" 2>/dev/null; do

    for pid in "${PIDS[@]}"; do

        if [[ "$pid" == "$MISSION_PID" ]]; then
            continue
        fi

        if ! kill -0 "$pid" 2>/dev/null; then
            echo "ERROR: Required process exited"
            exit 1
        fi

    done

    sleep 1
done

wait "$MISSION_PID"

echo "Mission ended. Saving results."

sleep 3
