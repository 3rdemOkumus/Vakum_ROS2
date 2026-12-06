#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
if [[ ! -f "$WS/install/setup.bash" ]]; then
    echo "Once rbuild ile derleme yap." >&2
    exit 1
fi
case "${1:-}" in
    show) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 interface show vacuum_interfaces/msg/VacuumStatus' bash "$WS" ;;
    echo) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 topic echo /vacuum_status' bash "$WS" ;;
    info) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 topic info /vacuum_status' bash "$WS" ;;
    read) exec pixi run bash -c 'source "$1/install/setup.bash" && exec python "$1/05_custom_message/status_reader.py"' bash "$WS" ;;
    *) echo "Kullanim: rmsgtool show|echo|info|read"; exit 2 ;;
esac
