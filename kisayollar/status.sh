#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
exec pixi run bash -c '
    echo "=== AKTIF NODE LISTESI ==="
    ros2 node list || exit
    echo "=== AKTIF TOPIC LISTESI ==="
    ros2 topic list || exit
    echo "=== VAKUM HABERLESME DURUMU ==="
    ros2 topic info /vacuum_1 || echo "/vacuum_1 bulunamadi veya sorgulanamadi."
'
