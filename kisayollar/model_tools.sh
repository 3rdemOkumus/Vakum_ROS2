#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"

check_deps() {
    pixi run bash -c '
        missing=0
        if command -v xacro >/dev/null && python -c "import xacro" >/dev/null 2>&1; then
            echo "[OK] xacro"
        else
            echo "[EKSIK] xacro (ros-lyrical-xacro)"
            missing=1
        fi
        for p in robot_state_publisher tf2_ros sensor_msgs geometry_msgs nav_msgs rcl_interfaces launch_ros ros2launch; do
            if ros2 pkg prefix "$p" >/dev/null 2>&1; then
                echo "[OK] $p"
            else
                echo "[EKSIK] $p (ros-lyrical-${p//_/-})"
                missing=1
            fi
        done
        if ros2 pkg prefix rviz2 >/dev/null 2>&1; then
            echo "[OK] rviz2"
        else
            echo "[ISTEGE BAGLI] rviz2 (ros-lyrical-rviz2)"
        fi
        exit "$missing"
    '
}

case "${1:-}" in
    deps) check_deps ;;
    install)
        # Explicit user-invoked installation; modify only the active Pixi project.
        missing="$(pixi run bash -c '
            if ! command -v xacro >/dev/null || ! python -c "import xacro" >/dev/null 2>&1; then
                echo ros-lyrical-xacro
            fi
            for p in robot_state_publisher tf2_ros sensor_msgs geometry_msgs nav_msgs rcl_interfaces launch_ros ros2launch rviz2; do
                if ! ros2 pkg prefix "$p" >/dev/null 2>&1; then
                    echo "ros-lyrical-${p//_/-}"
                fi
            done
        ')"
        if [[ -n "$missing" ]]; then
            mapfile -t packages <<< "$missing"
            printf 'Pixi paketleri: %s\n' "${packages[*]}"
            pixi add "${packages[@]}"
        fi
        check_deps
        ;;
    xml)
        exec pixi run xacro "$WS/src/vacuum_description/urdf/robot.urdf.xacro"
        ;;
    launch|tf|joints|static|rviz|drive|stop|odom)
        if [[ ! -f "$WS/install/vacuum_description/share/vacuum_description/package.xml" && ! -f "$WS/install/share/vacuum_description/package.xml" ]]; then
            echo "vacuum_description kurulu degil. Once rmodel deps, sonra rbuild." >&2
            exit 1
        fi
        case "$1" in
            launch)
                check_deps
                shift
                exec pixi run bash -c 'source "$1/install/setup.bash" && shift && exec ros2 launch vacuum_description model.launch.py "$@"' bash "$WS" "$@" ;;
            tf) shift; if [[ $# -ne 2 ]]; then echo "Kullanim: rmodel tf BASE TARGET"; exit 2; fi
                exec pixi run bash -c 'source "$1/install/setup.bash" && shift && exec ros2 run tf2_ros tf2_echo "$@"' bash "$WS" "$@" ;;
            joints) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 topic echo /joint_states' bash "$WS" ;;
            static) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 topic echo /tf_static --qos-durability transient_local --qos-reliability reliable --once' bash "$WS" ;;
            rviz) exec pixi run bash -c 'source "$1/install/setup.bash" && exec ros2 run rviz2 rviz2' bash "$WS" ;;
            drive)
                if [[ $# -ne 3 || ! "$2" =~ ^-?[0-9]+([.][0-9]+)?$ || ! "$3" =~ ^-?[0-9]+([.][0-9]+)?$ ]]; then
                    echo "Kullanim: rmodel drive 0.1 0.0 (m/s, rad/s)"; exit 2
                fi
                exec pixi run ros2 topic pub -r 10 /model/cmd_vel geometry_msgs/msg/Twist "{linear: {x: $2}, angular: {z: $3}}" ;;
            stop) exec pixi run ros2 topic pub --once /model/cmd_vel geometry_msgs/msg/Twist '{}' ;;
            odom) exec pixi run ros2 topic echo /model/odom ;;
        esac
        ;;
    *) echo "Kullanim: rmodel deps|install|xml|launch|tf BASE TARGET|joints|static|rviz|drive V W|stop|odom"; exit 2 ;;
esac
