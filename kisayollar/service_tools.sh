#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
case "${1:-}" in
    list) exec pixi run ros2 service list -t ;;
    show) exec pixi run ros2 interface show std_srvs/srv/SetBool ;;
    type) exec pixi run ros2 service type /fan_enable ;;
    *) echo "Kullanim: rservicetool list|show|type"; exit 2 ;;
esac
