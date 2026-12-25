#!/usr/bin/env bash
# 仅底盘一键启动：CAN(1M/5M FD) + chassis bringup（control/manager/手柄/IMU）。
# 接口默认按 frog 拓扑为 can0（先跑 scripts/can/init_can.sh 统一改名）；
# 单适配器临时台架若枚举为 can1，可用 CHASSIS_CAN=can1 覆盖。
# 用法：./scripts/bringup/start_chassis.sh            # 前台跑 launch（Ctrl+C 全停）
#       ./scripts/bringup/start_chassis.sh bg        # 后台跑，日志 /tmp/chassis_launch.log
#       ./scripts/bringup/start_chassis.sh status    # 看关键进程与话题
#       ./scripts/bringup/start_chassis.sh stop      # 全停
set -e
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
LOG=/tmp/chassis_launch.log
CHASSIS_CAN="${CHASSIS_CAN:-can0}"

source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
export ACADOS_SOURCE_DIR="$HOME/myk/deps/acados-v0.6.0"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:$LD_LIBRARY_PATH"

# CAN：拉起底盘接口（仲裁 1M / 数据 5M / FD），其余接口不动
sudo -n ip link set "$CHASSIS_CAN" down
sudo -n ip link set "$CHASSIS_CAN" type can bitrate 1000000 sample-point 0.75 \
    dbitrate 5000000 dsample-point 0.75 fd on
sudo -n ip link set "$CHASSIS_CAN" up

# 环境自检：LD_LIBRARY_PATH 必须含 engibot_interfaces，否则 dlopen 必挂
ld_count=$(echo "$LD_LIBRARY_PATH" | tr ':' '\n' | grep -c engibot_interfaces)
if [ "$ld_count" -eq 0 ]; then
    echo "[start_chassis] 错误：LD_LIBRARY_PATH 缺少 engibot_interfaces" >&2
    exit 1
fi

case "${1:-}" in
    status)
        pgrep -af 'ros2_control_node|engibot_manager|gamepad_input|chassis_imu' | sed 's/^/  /'
        ros2 control list_hardware_interfaces 2>/dev/null | head -20
        ;;
    stop)
        pkill -f 'ros2 launch engibot_chassis' 2>/dev/null || true
        pkill -f ros2_control_node 2>/dev/null || true
        pkill -f engibot_manager 2>/dev/null || true
        pkill -f gamepad_input 2>/dev/null || true
        pkill -f gamepad_capture_linux 2>/dev/null || true
        pkill -f chassis_imu_node 2>/dev/null || true
        pkill -f robot_state_publisher 2>/dev/null || true
        pkill -f 'controller_manager/spawner' 2>/dev/null || true
        pkill -f gamepad_monitor 2>/dev/null || true
        sleep 1
        echo "[start_chassis] 已停止"
        ;;
    bg)
        nohup ros2 launch engibot_chassis_bringup engibot_chassis.launch.py \
            chassis_can_port:="$CHASSIS_CAN" use_imu:=true imu_port:=/dev/ttyACM0 \
            </dev/null > "$LOG" 2>&1 &
        echo "[start_chassis] 后台启动中，日志 $LOG（进程 $!）"
        ;;
    *)
        exec ros2 launch engibot_chassis_bringup engibot_chassis.launch.py \
            chassis_can_port:="$CHASSIS_CAN" use_imu:=true imu_port:=/dev/ttyACM0
        ;;
esac
