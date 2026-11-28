#!/usr/bin/env bash

set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
TARGET="${1:-oscar@172.20.10.6}"

ARCHIVE="/tmp/oscar_red_tape.tar.gz"

echo "Preparing OSCAR deployment..."

tar \
    --exclude='ros2_ws/build' \
    --exclude='ros2_ws/install' \
    --exclude='ros2_ws/log' \
    --exclude='__pycache__' \
    --exclude='results' \
    -czf "$ARCHIVE" \
    -C "$ROOT" .

echo "Transferring software..."

scp "$ARCHIVE" "$TARGET:/tmp/oscar_red_tape.tar.gz"

ssh "$TARGET" '
set -e

mkdir -p ~/OSCAR_red_tape_deploy

tar -xzf /tmp/oscar_red_tape.tar.gz \
    -C ~/OSCAR_red_tape_deploy

chmod +x ~/OSCAR_red_tape_deploy/scripts/*.py

echo "OSCAR software transferred successfully."
'

echo "Deployment transfer complete."
