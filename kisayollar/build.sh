#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
echo "ROS 2 - Derleme: $WS"
pixi run bash -c 'cd "$1" && shift && exec colcon build --base-paths src "$@"' bash "$WS" "$@"
echo "Derleme tamamlandi!"
