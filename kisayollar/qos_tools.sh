#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
case "${1:-}" in
    pub|sub) exec pixi run python "$WS/08_qos/qos_lab.py" "$@" ;;
    info) exec pixi run ros2 topic info /qos_test -v ;;
    rmw) exec pixi run python -c 'from rclpy.utilities import get_rmw_implementation_identifier; print(get_rmw_implementation_identifier())' ;;
    *) echo "Kullanim: rqos pub|sub [--reliability reliable|best_effort] [--durability volatile|transient_local] [--history keep_last|keep_all] [--depth N] [--hz HZ] [--count N] | info | rmw"; exit 2 ;;
esac
