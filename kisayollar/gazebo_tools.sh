#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
WORLD="$WS/11_gazebo/vacuum_lab.sdf"
# Isolate this educational simulator from other Gazebo worlds.
export GZ_PARTITION="${VACUUM_GZ_PARTITION:-vacuum_ros2_${USER:-user}}"

# Gazebo Jetty and ROS 2 Lyrical were installed as separate Pixi projects.
GZ_DIR="${ROS2_GAZEBO_DIR:-$HOME/Gazebo_Jetty_Test}"

select_gz() {
    if [[ -f "$GZ_DIR/pixi.toml" ]] && pixi run --manifest-path "$GZ_DIR/pixi.toml" gz sim --versions >/dev/null 2>&1; then
        GZ_RUN=(pixi run --manifest-path "$GZ_DIR/pixi.toml")
        GZ_SOURCE="$GZ_DIR"
    elif pixi run gz sim --versions >/dev/null 2>&1; then
        GZ_RUN=(pixi run)
        GZ_SOURCE="$PIXI_DIR"
    elif command -v gz >/dev/null && gz sim --versions >/dev/null 2>&1; then
        GZ_RUN=()
        GZ_SOURCE="system PATH"
    else
        echo "Gazebo Sim bulunamadi. Kontrol edilen ortamlar:" >&2
        printf '  %s\n' "$GZ_DIR" "$PIXI_DIR" "system PATH" >&2
        if [[ -f "$GZ_DIR/pixi.toml" ]]; then
            pixi run --manifest-path "$GZ_DIR/pixi.toml" gz sim --versions || true
        else
            echo "Pixi manifesti yok: $GZ_DIR/pixi.toml" >&2
        fi
        return 1
    fi
    GZ=("${GZ_RUN[@]}" gz)
    echo "Gazebo ortami: $GZ_SOURCE" >&2
}

launch_gui() {
    # Apply the previously working CachyOS AMD DRM workaround only to Gazebo.
    local -a gui_env=(env QT_QPA_PLATFORM=xcb)
    if [[ -r /usr/lib/libdrm.so.2 && -r /usr/lib/libdrm_amdgpu.so.1 && "${VACUUM_GZ_DRM_PRELOAD:-1}" != 0 ]]; then
        gui_env+=("LD_PRELOAD=/usr/lib/libdrm.so.2 /usr/lib/libdrm_amdgpu.so.1")
    fi
    exec "${GZ_RUN[@]}" "${gui_env[@]}" gz sim -r "$WORLD"
}

case "${1:-}" in
    deps)
        select_gz
        "${GZ[@]}" sim --versions
        if pixi run ros2 pkg prefix ros_gz_bridge; then
            echo "[OK] ros_gz_bridge"
        else
            echo "[EKSIK] ros_gz_bridge; rgz install veya yerel rgz native-drive"
        fi
        ;;
    install)
        pixi add ros-lyrical-ros-gz-bridge
        ;;
    launch|x11|server)
        select_gz
        case "$1" in
            x11) launch_gui ;;
            server) exec "${GZ[@]}" sim -s -r "$WORLD" ;;
            *) launch_gui ;;
        esac
        ;;
    bridge)
        exec pixi run ros2 run ros_gz_bridge parameter_bridge \
          '/vacuum_sim/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
          '/vacuum_sim/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
          '/vacuum_sim/camera_angle@std_msgs/msg/Float64]gz.msgs.Double' \
          '/vacuum_sim/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model'
        ;;
    drive)
        shift
        exec pixi run python "$WS/11_gazebo/drive.py" "$@"
        ;;
    stop)
        exec pixi run ros2 topic pub --once /vacuum_sim/cmd_vel geometry_msgs/msg/Twist '{}'
        ;;
    camera)
        shift
        if [[ $# -ne 1 || ! "$1" =~ ^-?[0-9]+([.][0-9]+)?$ ]]; then
            echo "Kullanim: rgz camera 0.5 (radyan, +/-1.57)"; exit 2
        fi
        if ! awk -v a="$1" 'BEGIN {exit !(a >= -1.57 && a <= 1.57)}'; then
            echo "Kamera siniri: +/-1.57 rad"; exit 2
        fi
        exec pixi run ros2 topic pub --once /vacuum_sim/camera_angle std_msgs/msg/Float64 "{data: $1}"
        ;;
    odom) exec pixi run ros2 topic echo /vacuum_sim/odom ;;
    joints) exec pixi run ros2 topic echo /vacuum_sim/joint_states ;;
    topics) select_gz; exec "${GZ[@]}" topic -l ;;
    native-drive)
        if [[ $# -ne 3 || ! "$2" =~ ^-?[0-9]+([.][0-9]+)?$ || ! "$3" =~ ^-?[0-9]+([.][0-9]+)?$ ]]; then
            echo "Kullanim: rgz native-drive 0.1 0.0"; exit 2
        fi
        if ! awk -v v="$2" -v w="$3" 'BEGIN {exit !(v >= -0.25 && v <= 0.25 && w >= -1.5 && w <= 1.5)}'; then
            echo "Hiz siniri: +/-0.25 m/s, +/-1.5 rad/s"; exit 2
        fi
        select_gz
        # A native command can persist until a zero command is received.
        zero() { "${GZ[@]}" topic -t /vacuum_sim/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0}, angular: {z: 0}' || true; }
        trap zero EXIT
        trap 'exit 130' INT TERM
        "${GZ[@]}" topic -t /vacuum_sim/cmd_vel -m gz.msgs.Twist -p "linear: {x: $2}, angular: {z: $3}"
        sleep 3
        ;;
    native-stop)
        select_gz
        exec "${GZ[@]}" topic -t /vacuum_sim/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0}, angular: {z: 0}'
        ;;
    *) echo "Kullanim: rgz deps|install|launch|x11|server|bridge|drive V W [s]|stop|camera RAD|odom|joints|topics|native-drive V W|native-stop"; exit 2 ;;
esac
