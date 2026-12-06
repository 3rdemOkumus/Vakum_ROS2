#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
exec pixi run bash -c '
    echo "=== NODE LISTESI ==="
    ros2 node list || exit
    for topic in /vacuum_1 /vacuum_2 /pressure_difference; do
        echo "=== $topic ==="
        ros2 topic info "$topic" || echo "Topic bulunamadi veya sorgulanamadi."
    done
'
