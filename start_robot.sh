#!/usr/bin/env bash
# 底盘 + 上装（gantry + shooter）联合台架一键启动，含 MHE（swerve_controller mhe.yaml）。
# 三条 CAN：ChassisCan（底盘，FD 1M/5M） / UpperDmCan（gantry_y + shooter pitch/yaw，FD） /
# DjiCan（gantry_x + 3 发射电机，经典 CAN 1M）。
# 接口默认 can1 / can2 / can3，可用环境变量覆盖，例如：
#   CHASSIS_CAN=can1 UPPER_DM_CAN=can2 DJI_CAN=can3 ./scripts/bringup/start_robot.sh bg
# 用法：./scripts/bringup/start_robot.sh [bg|status|stop]
set -e
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
LOG=/tmp/robot_launch.log

CHASSIS_CAN="${CHASSIS_CAN:-can1}"
UPPER_DM_CAN="${UPPER_DM_CAN:-can2}"
DJI_CAN="${DJI_CAN:-can3}"

source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
export ACADOS_SOURCE_DIR="$HOME/myk/deps/acados-v0.6.0"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:$LD_LIBRARY_PATH"

setup_can_fd() {
    local ifc="$1"
    ip link show "$ifc" >/dev/null 2>&1 || { echo "[start_robot] 找不到接口 $ifc（现有：$(ip -br link | awk '/^can/{printf "%s ",$1}')）" >&2; exit 1; }
    sudo -n ip link set "$ifc" down
    sudo -n ip link set "$ifc" type can bitrate 1000000 sample-point 0.75 \
        dbitrate 5000000 dsample-point 0.75 fd on
    sudo -n ip link set "$ifc" up
}
setup_can_classic() {
    local ifc="$1"
    ip link show "$ifc" >/dev/null 2>&1 || { echo "[start_robot] 找不到接口 $ifc（现有：$(ip -br link | awk '/^can/{printf "%s ",$1}')）" >&2; exit 1; }
    sudo -n ip link set "$ifc" down
    sudo -n ip link set "$ifc" type can bitrate 1000000
    sudo -n ip link set "$ifc" up
}

case "${1:-}" in
    status)
        echo "CAN: CHASSIS=$CHASSIS_CAN UPPER_DM=$UPPER_DM_CAN DJI=$DJI_CAN"
        ip -details link show 2>/dev/null | grep -E '^[0-9]+: can|bitrate|fd' | head -12
        pgrep -af 'ros2_control_node|engibot_manager|gamepad_input|chassis_imu' | sed 's/^/  /'
        ros2 control list_controllers 2>/dev/null
        ;;
    stop)
        pkill -f 'ros2 launch engibot_robot' 2>/dev/null || true
        pkill -f ros2_control_node 2>/dev/null || true
        pkill -f engibot_manager 2>/dev/null || true
        pkill -f gamepad_input 2>/dev/null || true
        pkill -f gamepad_capture_linux 2>/dev/null || true
        pkill -f chassis_imu_node 2>/dev/null || true
        pkill -f robot_state_publisher 2>/dev/null || true
        pkill -f 'controller_manager/spawner' 2>/dev/null || true
        pkill -f gamepad_monitor 2>/dev/null || true
        sleep 1
        echo "[start_robot] 已停止"
        ;;
    bg)
        setup_can_fd "$CHASSIS_CAN"
        setup_can_fd "$UPPER_DM_CAN"
        setup_can_classic "$DJI_CAN"
        nohup ros2 launch engibot_robot_bringup engibot_robot.launch.py \
            chassis_can_port:="$CHASSIS_CAN" upper_dm_can_port:="$UPPER_DM_CAN" \
            dji_can_port:="$DJI_CAN" use_imu:=true imu_port:=/dev/ttyACM0 \
            </dev/null > "$LOG" 2>&1 &
        echo "[start_robot] 后台启动中，日志 $LOG（进程 $!）"
        ;;
    *)
        setup_can_fd "$CHASSIS_CAN"
        setup_can_fd "$UPPER_DM_CAN"
        setup_can_classic "$DJI_CAN"
        exec ros2 launch engibot_robot_bringup engibot_robot.launch.py \
            chassis_can_port:="$CHASSIS_CAN" upper_dm_can_port:="$UPPER_DM_CAN" \
            dji_can_port:="$DJI_CAN" use_imu:=true imu_port:=/dev/ttyACM0
        ;;
esac
