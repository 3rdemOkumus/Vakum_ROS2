#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
if [[ ! -f "$WS/install/setup.bash" ]]; then
    echo "Once rbuild ile derleme yap." >&2
    exit 1
fi
case "${1:-}" in
    server) shift; exec pixi run bash -c 'source "$1/install/setup.bash" && ws="$1" && shift && exec python "$ws/07_action/move_server.py" "$@"' bash "$WS" "$@" ;;
    move) shift; exec pixi run bash -c 'source "$1/install/setup.bash" && ws="$1" && shift && exec python "$ws/07_action/move_client.py" "$@"' bash "$WS" "$@" ;;
    list) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 action list -t' bash "$WS" ;;
    info) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 action info /move_distance' bash "$WS" ;;
    show) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 interface show vacuum_interfaces/action/MoveDistance' bash "$WS" ;;
    *) echo "Kullanim: raction server|move|list|info|show"; exit 2 ;;
esac
