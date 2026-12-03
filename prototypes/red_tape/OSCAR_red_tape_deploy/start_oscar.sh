#!/usr/bin/env bash

set -eo pipefail

ROOT="$HOME/oscar_ros/red_tape"
CONTAINER="oscar-ros-lidar"

if [[ "${1:-}" != "--run" ]]; then
    echo "Usage: bash start_oscar.sh --run"
    echo "The rover will move autonomously."
    exit 1
fi

test -d "$ROOT"
test -c /dev/ttyUSB0
test -c /dev/ttyAMA0

command -v rpicam-vid >/dev/null

sudo -v

if sudo docker ps --format '{{.Names}}' \
    | grep -qx oscar-ros-prototype; then

    echo "ERROR: Competing OSCAR container is running"
    exit 1
fi

#Clear old processes without deleting the container
sudo docker stop -t 5 "$CONTAINER" >/dev/null
sudo docker start "$CONTAINER" >/dev/null

mkdir -p "$ROOT/results"

if [[ -d "$ROOT/results/latest" ]]; then

    sudo mv "$ROOT/results/latest" \
        "$ROOT/results/$(date +%Y%m%d_%H%M%S)_previous"

fi

mkdir -p "$ROOT/results/latest/logs"

CAMERA_PID=""

cleanup() {
    echo "Shutting down rover"

    timeout 5 sudo docker exec "$CONTAINER" bash -c '
        source /opt/ros/jazzy/setup.bash

        timeout 3 ros2 topic pub --once \
            /pico/arm std_msgs/msg/Bool \
            "{data: false}"
    ' >/dev/null 2>&1 || true

    if [[ -n "$CAMERA_PID" ]]; then
        kill -TERM -- "-$CAMERA_PID" 2>/dev/null || true
    fi

    sudo docker stop -t 5 "$CONTAINER" >/dev/null || true

    sudo chown -R "$(id -u):$(id -g)" \
        "$ROOT/results" || true

    echo "Results: $ROOT/results/latest"
}

trap cleanup EXIT
trap 'exit 130' INT TERM

#Start native Pi camera and pipe JPEG frames into Docker
setsid bash -o pipefail -c '
    rpicam-vid \
        --nopreview \
        --timeout 0 \
        --width 640 \
        --height 480 \
        --framerate 5 \
        --codec mjpeg \
        --autofocus-mode continuous \
        --output - |
    sudo docker exec -i oscar-ros-lidar bash -c "
        source /opt/ros/jazzy/setup.bash
        cd /workspace/red_tape
        set -a
        source config/hardware.env
        set +a
        /usr/bin/python3 scripts/camera_publisher.py
    "
' > "$ROOT/results/latest/logs/camera.log" 2>&1 &

CAMERA_PID=$!

sleep 2

if ! kill -0 "$CAMERA_PID" 2>/dev/null; then
    echo "ERROR: Camera stream failed"
    cat "$ROOT/results/latest/logs/camera.log"
    exit 1
fi

sudo docker exec \
    -e OSCAR_ARM=1 \
    "$CONTAINER" \
    bash /workspace/red_tape/scripts/start_inside.sh
