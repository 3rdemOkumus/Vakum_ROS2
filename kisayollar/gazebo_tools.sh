#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
WORLD="$WS/11_gazebo/vacuum_lab.sdf"
# CAD experiment uses the same ROS/Gazebo topics, but a separate world.
case "${1:-}" in
    cad|cad-software|cad-server)
        WORLD="$WS/12_cad_gazebo/cad_lab.sdf"
        export GZ_SIM_RESOURCE_PATH="$WS/src${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
        ;;
esac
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

select_bridge() {
    local dir
    local -a candidates
    if [[ -n "${ROS2_BRIDGE_DIR:-}" ]]; then
        candidates=("$ROS2_BRIDGE_DIR")
    else
        candidates=("$PIXI_DIR" "$HOME/ROS2_Egitim" "$GZ_DIR")
    fi
    for dir in "${candidates[@]}"; do
        if [[ -f "$dir/pixi.toml" ]] && pixi run --manifest-path "$dir/pixi.toml" ros2 pkg prefix ros_gz_bridge >/dev/null 2>&1; then
            BRIDGE_RUN=(pixi run --manifest-path "$dir/pixi.toml")
            echo "Bridge ortami: $dir" >&2
            return 0
        fi
    done
    echo "ros_gz_bridge bulunamadi. Kontrol edilen ortamlar:" >&2
    printf '  %s\n' "${candidates[@]}" >&2
    echo "rgz install ile ROS2_Robot ortaminda kurulumu deneyebilir veya rgz native-drive kullanabilirsin." >&2
    return 1
}

launch_gui() {
    # Apply the previously working CachyOS AMD DRM workaround only to Gazebo.
    local mode="${1:-default}"
    local -a gui_env=(env)
    if [[ "$mode" == intel || "$mode" == software ]]; then
        gui_env+=(-u __NV_PRIME_RENDER_OFFLOAD -u __GLX_VENDOR_LIBRARY_NAME -u __VK_LAYER_NV_optimus -u __EGL_VENDOR_LIBRARY_FILENAMES -u LD_PRELOAD)
    fi
    gui_env+=(QT_QPA_PLATFORM=xcb)
    if [[ "$mode" == intel || "$mode" == software ]]; then
        gui_env+=(DRI_PRIME=0)
    fi
    if [[ "$mode" == software ]]; then
        gui_env+=(LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe)
    fi
    if [[ -r /usr/lib/libdrm.so.2 && -r /usr/lib/libdrm_amdgpu.so.1 && "$mode" != software && "${VACUUM_GZ_DRM_PRELOAD:-1}" != 0 ]]; then
        gui_env+=("LD_PRELOAD=/usr/lib/libdrm.so.2 /usr/lib/libdrm_amdgpu.so.1")
    fi
    if [[ "$WORLD" == "$WS/12_cad_gazebo/cad_lab.sdf" ]]; then
        run_cad "${GZ_RUN[@]}" "${gui_env[@]}" gz sim -r -v 4 "$WORLD"
    elif [[ "$WORLD" == "$WS/13_autonomous_climb/.runtime/climb.sdf" || "$WORLD" == "$WS"/14_sharp_transition/.runtime/*/ramp.sdf || "$WORLD" == "$WS"/15_fax_tasarim/.runtime/*/ramp.sdf ]]; then
        run_climb_gui "${GZ_RUN[@]}" "${gui_env[@]}" gz sim -r -v 4 "$WORLD"
    else
        exec "${GZ_RUN[@]}" "${gui_env[@]}" gz sim -r -v 4 "$WORLD"
    fi
}

# Marker animation is optional and independent from physical torque.
run_climb_gui() {
    local pid="" status=0
    if [[ "${VACUUM_CLIMB_PADS:-1}" != 0 ]]; then
        "${GZ_RUN[@]}" python "$WS/13_autonomous_climb/climb_pads.py" &
        pid=$!
    fi
    cleanup_climb() {
        if [[ -n "$pid" ]]; then
            kill "$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
        fi
    }
    trap cleanup_climb EXIT
    trap 'exit 130' INT TERM
    "$@" || status=$?
    cleanup_climb
    trap - EXIT INT TERM
    return "$status"
}

# Synchronize only the rear motor joints and animate pads from native belt odometry.
run_cad() {
    local helper_pid=""
    local -a opts=()
    [[ "$1" == "--headless" ]] && { opts+=(--no-markers); shift; }
    if "${GZ_RUN[@]}" python "$WS/12_cad_gazebo/track_motion.py" --probe "${opts[@]}"; then
        "${GZ_RUN[@]}" python "$WS/12_cad_gazebo/track_motion.py" "${opts[@]}" &
        helper_pid=$!
    else
        echo "CAD: Arka motor- palet surucusu icin once rgz cad-deps (Jetty Python paketleri) calistir." >&2
        return 1
    fi
    cleanup_cad() {
        if [[ -n "$helper_pid" ]]; then
            kill "$helper_pid" 2>/dev/null || true
            wait "$helper_pid" 2>/dev/null || true
        fi
    }
    trap cleanup_cad EXIT
    trap 'exit 130' INT TERM
    local status=0
    "$@" || status=$?
    cleanup_cad
    trap - EXIT INT TERM
    return "$status"
}

# ApplyLinkWrench sums persistent forces; clear prior force before replacing it.
vacuum_set() {
    local chamber="$1" pressure="$2" force
    local name="vacuum_cad_v1::vacuum_${chamber}"
    local prefix="/world/vacuum_cad_lab/wrench"
    force=$(awk -v p="$pressure" 'BEGIN {printf "%.6f", p * 0.04}')
    "${GZ[@]}" topic -t "$prefix/clear" -m gz.msgs.Entity -p "name: \"$name\", type: LINK"
    sleep 0.2
    if awk -v p="$pressure" 'BEGIN {exit !(p > 0)}'; then
        "${GZ[@]}" topic -t "$prefix/persistent" -m gz.msgs.EntityWrench \
            -p "entity: {name: \"$name\", type: LINK}, wrench: {force: {z: -$force}}"
    fi
    echo "$chamber: $pressure Pa -> $force N (-Z, yatay zemin)"
}

case "${1:-}" in
    deps)
        select_gz
        "${GZ[@]}" sim --versions
        if select_bridge; then
            "${BRIDGE_RUN[@]}" ros2 pkg prefix ros_gz_bridge
        fi
        ;;
    install)
        pixi add ros-lyrical-ros-gz-bridge
        ;;
    launch|x11|intel|software|server|cad|cad-software|cad-server)
        select_gz
        case "$1" in
            intel|software) launch_gui "$1" ;;
            cad-software) launch_gui software ;;
            cad-server) run_cad --headless "${GZ[@]}" sim -s -r "$WORLD" ;;
            x11) launch_gui ;;
            server) exec "${GZ[@]}" sim -s -r "$WORLD" ;;
            *) launch_gui ;;
        esac
        ;;
    climb|climb-intel|climb-software|climb-server)
        select_gz
        CLIMB_DIR="$WS/13_autonomous_climb"
        export GZ_SIM_RESOURCE_PATH="$WS/src${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
        export GZ_SIM_SYSTEM_PLUGIN_PATH="$CLIMB_DIR${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
        export PYTHONPATH="$CLIMB_DIR${PYTHONPATH:+:$PYTHONPATH}"
        if ! "${GZ_RUN[@]}" python -c 'from gz.sim import Joint, Link, Model; from gz.math import Vector3d; from gz.transport import Node; from gz.msgs.stringmsg_pb2 import StringMsg'; then
            echo 'Gazebo Python API eksik. Once rgz climb-deps.' >&2
            exit 1
        fi
        "${GZ_RUN[@]}" python "$CLIMB_DIR/generate.py" "${@:2}"
        WORLD="$CLIMB_DIR/.runtime/climb.sdf"
        case "$1" in
            climb-server) exec "${GZ[@]}" sim -s -r -v 4 "$WORLD" ;;
            climb-intel) unset QT_XCB_GL_INTEGRATION; launch_gui intel ;;
            climb-software) launch_gui software ;;
            *) launch_gui ;;
        esac
        ;;
    climb-deps)
        select_gz
        if [[ "$GZ_SOURCE" == "system PATH" ]]; then
            echo "Sistem Gazebo icin Sim 10 Python sistem ve Transport 15 baglarini kur." >&2
            exit 1
        fi
        pixi add --manifest-path "$GZ_SOURCE/pixi.toml" 'gz-sim-python=10.*' 'gz-transport-python=15.*'
        ;;
    climb-bridge)
        select_bridge
        exec "${BRIDGE_RUN[@]}" ros2 run ros_gz_bridge parameter_bridge \
            '/climb/state@std_msgs/msg/String[gz.msgs.StringMsg' \
            '/climb/command@std_msgs/msg/String]gz.msgs.StringMsg'
        ;;
    climb-auto)
        exec pixi run python "$WS/13_autonomous_climb/ros_auto.py" "${@:2}"
        ;;
    climb-fault)
        case "${2:-}" in
            front|rear|both) ;;
            *) echo "Kullanim: rgz climb-fault front|rear|both" >&2; exit 2 ;;
        esac
        exec pixi run ros2 topic pub --once /climb/fault std_msgs/msg/String "{data: '$2'}"
        ;;
    climb-check)
        exec python "$WS/13_autonomous_climb/physics.py"
        ;;
    ramp30*|ramp60*|ramp90*)
        # Ayri ayri 0->30, 0->60, 0->90 keskin gecis dunyalari (F310 ile elle surus).
        if [[ ! "$1" =~ ^ramp(30|60|90)(-intel|-software|-server)?$ ]]; then
            echo "Kullanim: rgz ramp30|ramp60|ramp90[-intel|-software|-server] [--burun kisa] [--radius M] [--mu K]" >&2; exit 2
        fi
        angle="${BASH_REMATCH[1]}"; mode="${BASH_REMATCH[2]#-}"
        select_gz
        RAMP="$WS/14_sharp_transition"
        export GZ_SIM_RESOURCE_PATH="$WS/src${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
        export GZ_SIM_SYSTEM_PLUGIN_PATH="$RAMP${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
        export PYTHONPATH="$RAMP:$WS/13_autonomous_climb${PYTHONPATH:+:$PYTHONPATH}"
        if ! "${GZ_RUN[@]}" python -c 'import sdformat; from gz.sim import Joint, Link, Model; from gz.math import Vector3d; from gz.transport import Node'; then
            echo 'Gazebo Python API eksik. Once rgz ramp-deps.' >&2
            exit 1
        fi
        WORLD=$("${GZ_RUN[@]}" python "$RAMP/world.py" "$angle" "${@:2}" | tail -n 1)
        export RAMP_DIR="$(dirname -- "$WORLD")"
        case "$mode" in
            server) exec "${GZ[@]}" sim -s -r -v 4 "$WORLD" ;;
            intel) unset QT_XCB_GL_INTEGRATION; launch_gui intel ;;
            software) launch_gui software ;;
            *) launch_gui ;;
        esac
        ;;
    fax30*|fax60*|fax90*)
        # Yeni FAX tasarimi (15_fax_tasarim): ayni simulasyon kodu, yalniz model/olculer farkli.
        if [[ ! "$1" =~ ^fax(30|60|90)(-intel|-software|-server)?$ ]]; then
            echo "Kullanim: rgz fax30|fax60|fax90[-intel|-software|-server] [--radius M] [--mu K]" >&2; exit 2
        fi
        angle="${BASH_REMATCH[1]}"; mode="${BASH_REMATCH[2]#-}"
        select_gz
        FAX="$WS/15_fax_tasarim"
        export GZ_SIM_RESOURCE_PATH="$WS/src${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
        export GZ_SIM_SYSTEM_PLUGIN_PATH="$FAX${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
        export PYTHONPATH="$FAX:$WS/13_autonomous_climb${PYTHONPATH:+:$PYTHONPATH}"
        if ! "${GZ_RUN[@]}" python -c 'import sdformat; from gz.sim import Joint, Link, Model; from gz.math import Vector3d; from gz.transport import Node'; then
            echo 'Gazebo Python API eksik. Once rgz ramp-deps.' >&2
            exit 1
        fi
        WORLD=$("${GZ_RUN[@]}" python "$FAX/world.py" "$angle" "${@:2}" | tail -n 1)
        export RAMP_DIR="$(dirname -- "$WORLD")"
        case "$mode" in
            server) exec "${GZ[@]}" sim -s -r -v 4 "$WORLD" ;;
            intel) unset QT_XCB_GL_INTEGRATION; launch_gui intel ;;
            software) launch_gui software ;;
            *) launch_gui ;;
        esac
        ;;
    fax-build)
        # STEP -> SDF/URDF/mesh (cadquery gerekir: pip install cadquery trimesh numpy)
        exec python "$WS/15_fax_tasarim/build_fax.py" "${@:2}"
        ;;
    fax-trial)
        select_gz
        export PYTHONPATH="$WS/15_fax_tasarim:$WS/13_autonomous_climb${PYTHONPATH:+:$PYTHONPATH}"
        exec "${GZ_RUN[@]}" python "$WS/15_fax_tasarim/trial.py" "${@:2}"
        ;;
    fax-test)
        exec pixi run python "$WS/15_fax_tasarim/test_fax.py"
        ;;
    ramp-bridge)
        select_bridge
        exec "${BRIDGE_RUN[@]}" ros2 run ros_gz_bridge parameter_bridge \
            '/climb/state@std_msgs/msg/String[gz.msgs.StringMsg' \
            '/ramp/command@std_msgs/msg/String]gz.msgs.StringMsg'
        ;;
    ramp-joy)
        exec pixi run ros2 run joy joy_node --ros-args -p deadzone:=0.05 -p autorepeat_rate:=20.0
        ;;
    ramp-teleop)
        exec pixi run python "$WS/14_sharp_transition/teleop.py" "${@:2}"
        ;;
    ramp-deps)
        select_gz
        if [[ "$GZ_SOURCE" == "system PATH" ]]; then
            echo "Sistem Gazebo icin Sim 10 Python, sdformat Python ve Transport 15 baglarini kur." >&2
        else
            pixi add --manifest-path "$GZ_SOURCE/pixi.toml" 'gz-sim-python=10.*' 'gz-transport-python=15.*' sdformat-python
        fi
        pixi add ros-lyrical-joy ros-lyrical-ros-gz-bridge
        ;;
    ramp-trial|ramp-matrix)
        select_gz
        script=trial.py; [[ "$1" == ramp-matrix ]] && script=matrix.py
        export PYTHONPATH="$WS/14_sharp_transition:$WS/13_autonomous_climb${PYTHONPATH:+:$PYTHONPATH}"
        exec "${GZ_RUN[@]}" python "$WS/14_sharp_transition/$script" "${@:2}"
        ;;
    ramp-test)
        exec pixi run python "$WS/14_sharp_transition/test_ramp.py"
        ;;
    cad-deps)
        select_gz
        if [[ "$GZ_SOURCE" == "system PATH" ]]; then
            echo "Sistem Gazebo icin Jetty Python transport/msg paketlerini kur." >&2
            exit 1
        fi
        pixi add --manifest-path "$GZ_SOURCE/pixi.toml" 'gz-transport-python=15.*'
        ;;
    cad-motion)
        select_gz
        exec "${GZ_RUN[@]}" python "$WS/12_cad_gazebo/track_motion.py" "${@:2}"
        ;;
    vacuum)
        if [[ $# -ne 3 || ! "$2" =~ ^(front|rear|both|1|2)$ || ! "$3" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
            echo "Kullanim: rgz vacuum front|rear|both 0..6000 (Pa)"; exit 2
        fi
        if ! awk -v p="$3" 'BEGIN {exit !(p >= 0 && p <= 6000)}'; then
            echo "Basinç farki 0..6000 Pa"; exit 2
        fi
        select_gz
        if ! "${GZ[@]}" topic -l | grep -Fxq /world/vacuum_cad_lab/wrench/persistent; then
            echo "CAD modeli / wrench sistemi bulunamadi. Once rgz cad." >&2; exit 1
        fi
        case "$2" in
            front|1) vacuum_set front "$3" ;;
            rear|2) vacuum_set rear "$3" ;;
            both) vacuum_set front "$3"; vacuum_set rear "$3" ;;
        esac
        ;;
    bridge)
        select_bridge
        exec "${BRIDGE_RUN[@]}" ros2 run ros_gz_bridge parameter_bridge \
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
    *) echo "Kullanim: rgz deps|install|launch|x11|intel|software|server|cad|cad-software|cad-server|cad-deps|cad-motion|climb [--rtf N]|climb-intel [--rtf N]|climb-software|climb-server|climb-deps|climb-bridge|climb-auto [--cycles N] [--speed V] [--fault front|rear]|climb-fault front|rear|both|climb-check|ramp30|ramp60|ramp90|ramp-bridge|ramp-joy|ramp-teleop|ramp-deps|ramp-trial|ramp-matrix|ramp-test|fax30|fax60|fax90|fax-build|fax-trial|fax-test|vacuum CHAMBER PA|bridge|drive V W [s]|stop|camera RAD|odom|joints|topics|native-drive V W|native-stop"; exit 2 ;;
esac
