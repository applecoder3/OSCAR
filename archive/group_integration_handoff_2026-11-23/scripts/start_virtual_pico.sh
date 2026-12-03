#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/oscar_preflight:${PYTHONPATH:-}"

mkdir -p /tmp/oscar_uart
rm -f /tmp/oscar_uart/pi /tmp/oscar_uart/pico

pids=()
cleanup() {
    trap - EXIT INT TERM
    echo "Stopping virtual OSCAR..."
    for pid in "${pids[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

socat \
  PTY,link=/tmp/oscar_uart/pi,raw,echo=0 \
  PTY,link=/tmp/oscar_uart/pico,raw,echo=0 \
  >/tmp/oscar_socat.log 2>&1 &
pids+=("$!")

for i in {1..30}; do
    [[ -e /tmp/oscar_uart/pi && -e /tmp/oscar_uart/pico ]] && break
    sleep 0.1
done

python3 -u scripts/virtual_pico.py &
pids+=("$!")

python3 -m oscar_preflight.serial_bridge \
  --ros-args \
  -p enable_hardware:=true \
  -p port:=/tmp/oscar_uart/pi &
pids+=("$!")

python3 -m oscar_preflight.rear_odometry &
pids+=("$!")

echo "Virtual OSCAR started."
echo "UART bridge and odometry are running."
echo "Press Ctrl+C to stop everything."

wait
