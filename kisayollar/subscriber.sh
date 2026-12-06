#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
if [[ ! -f "$WS/install/setup.bash" ]]; then
    echo "Once rbuild ile derleme yap." >&2
    exit 1
fi
echo "BASINC SUBSCRIBER - C++"
exec pixi run bash -c 'source "$1/install/setup.bash" && shift && exec ros2 run vacuum_cpp pressure_subscriber "$@"' bash "$WS" "$@"
