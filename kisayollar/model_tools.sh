#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
case "${1:-}" in
    deps)
        exec pixi run bash -c 'set -e; for p in xacro robot_state_publisher tf2_ros sensor_msgs rcl_interfaces launch_ros ros2launch; do ros2 pkg prefix "$p"; done; command -v xacro'
        ;;
    xml)
        exec pixi run xacro "$WS/src/vacuum_description/urdf/robot.urdf.xacro"
        ;;
    launch|tf|joints|static|rviz)
        if [[ ! -f "$WS/install/setup.bash" ]]; then
            echo "Once rbuild ile derleme yap." >&2
            exit 1
        fi
        case "$1" in
            launch) shift; exec pixi run bash -c 'source "$1/install/setup.bash" && shift && exec ros2 launch vacuum_description model.launch.py "$@"' bash "$WS" "$@" ;;
            tf) shift; if [[ $# -ne 2 ]]; then echo "Kullanim: rmodel tf BASE TARGET"; exit 2; fi
                exec pixi run bash -c 'source "$1/install/setup.bash" && shift && exec ros2 run tf2_ros tf2_echo "$@"' bash "$WS" "$@" ;;
            joints) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 topic echo /joint_states' bash "$WS" ;;
            static) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 topic echo /tf_static --qos-durability transient_local --qos-reliability reliable --once' bash "$WS" ;;
            rviz) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 run rviz2 rviz2' bash "$WS" ;;
        esac
        ;;
    *) echo "Kullanim: rmodel deps|xml|launch|tf BASE TARGET|joints|static|rviz"; exit 2 ;;
esac
