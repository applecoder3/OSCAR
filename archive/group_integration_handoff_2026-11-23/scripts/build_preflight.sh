#!/usr/bin/env bash
# Run INSIDE the ROS Jazzy environment, e.g. Pi Docker container.
# Does not launch sensors or arm motors. Does not overwrite existing packages.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ $# -ge 1 ]]; then
    WS="$1"
elif [[ -d /workspace ]]; then
    WS=/workspace/ros2_ws
else
    WS="$HOME/ros2_ws"
fi
if ! command -v colcon >/dev/null 2>&1; then
    echo 'ERROR: colcon is not installed in this ROS environment' >&2; exit 2
fi
mkdir -p "$WS/src"
TARGET="$WS/src/oscar_preflight"
SOURCE="$ROOT/oscar_preflight"
if [[ -e "$TARGET" || -L "$TARGET" ]]; then
    if [[ ! -L "$TARGET" || "$(readlink -f "$TARGET")" != "$(readlink -f "$SOURCE")" ]]; then
        echo "ERROR: $TARGET already exists and is not our symlink; no changes made." >&2
        exit 3
    fi
else
    ln -s "$SOURCE" "$TARGET"
fi
cd "$WS"
colcon build --packages-select oscar_preflight --symlink-install --parallel-workers 2
echo "BUILD PASS if colcon above exited successfully. To activate:"
echo "source $WS/install/setup.bash"
echo 'Motors remain DISABLED until explicitly armed and firmware is compatible.'
