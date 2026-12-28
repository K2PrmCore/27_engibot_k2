#!/usr/bin/env bash
# 底盘 + 上装（gantry + shooter）联合台架一键启动，含 MHE（swerve_controller mhe.yaml）。
# 三条 CAN：ChassisCan（底盘，FD 1M/5M） / UpperDmCan（gantry_y + shooter pitch/yaw，FD） /
# DjiCan（gantry_x + 3 发射电机，经典 CAN 1M）。
# 默认按 frog 拓扑命名：can0=底盘、can1=上装 DM、can_dji=DJI（先跑 scripts/can/init_can.sh 统一改名）。
# 接口已手工配好同名时设 SKIP_INIT_CAN=1；也可用环境变量覆盖接口名。
# 用法：./scripts/bringup/start_robot.sh [bg|status|stop]，不带参数=前台运行，Ctrl+C 优雅退出并自动发失能帧
set -e
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
LOG=/tmp/robot_launch.log

CHASSIS_CAN="${CHASSIS_CAN:-can0}"
UPPER_DM_CAN="${UPPER_DM_CAN:-can1}"
DJI_CAN="${DJI_CAN:-can_dji}"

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
        # 等进程退净，顽固残留强杀（双开会互踩：同名 controller_manager 抢注册）
        for _ in 1 2 3 4; do
            pgrep -f 'engibot_robot.launch|ros2_control_node' >/dev/null || break
            sleep 1
        done
        pkill -9 -f 'engibot_robot.launch' 2>/dev/null || true
        pkill -9 -f ros2_control_node 2>/dev/null || true
        sleep 1
        if pgrep -f 'engibot_robot.launch|ros2_control_node' >/dev/null; then
            echo "[start_robot] 警告：仍有残留进程：" >&2
            pgrep -af 'engibot_robot.launch|ros2_control_node' >&2
        else
            echo "[start_robot] 已停止（进程已退净）"
        fi
        ;;
    bg)
        shift
        if [ "${SKIP_INIT_CAN:-0}" != "1" ]; then
            sudo -n bash "$WS_DIR/scripts/can/init_can.sh"
        fi
        nohup ros2 launch engibot_robot_bringup engibot_robot.launch.py \
            chassis_can_port:="$CHASSIS_CAN" upper_dm_can_port:="$UPPER_DM_CAN" \
            dji_can_port:="$DJI_CAN" use_imu:=true imu_port:=/dev/ttyACM0 "$@" \
            </dev/null > "$LOG" 2>&1 &
        echo "[start_robot] 后台启动中，日志 $LOG（进程 $!）"
        ;;
    *)
        if [ "${SKIP_INIT_CAN:-0}" != "1" ]; then
            sudo -n bash "$WS_DIR/scripts/can/init_can.sh"
        fi
        # 前台运行：Ctrl+C 第一轮触发 ros2 launch 优雅退出（deactivate 逐电机发失能帧），连按两轮强杀。
        # 输出同时落 /tmp/robot_launch.log，断开 ssh 不丢日志。
        ros2 launch engibot_robot_bringup engibot_robot.launch.py \
            chassis_can_port:="$CHASSIS_CAN" upper_dm_can_port:="$UPPER_DM_CAN" \
            dji_can_port:="$DJI_CAN" use_imu:=true imu_port:=/dev/ttyACM0 "$@" \
            2>&1 | tee "$LOG"
        ;;
esac
