#!/usr/bin/env bash
# 仅上装（gantry 龙门 + shooter 发射）一键启动：CAN(UpperDmCan FD / DjiCan 经典 CAN) + upper bringup。
# 注意：与底盘 bringup 共用 engibot_manager / /robot/control，台架请二选一，不要同时跑。
# 用法：./scripts/bringup/start_upper.sh            # 前台跑 launch（Ctrl+C 全停）
#       ./scripts/bringup/start_upper.sh bg        # 后台跑，日志 /tmp/upper_launch.log
#       ./scripts/bringup/start_upper.sh status    # 看关键进程与硬件接口
#       ./scripts/bringup/start_upper.sh stop      # 全停
set -e
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
LOG=/tmp/upper_launch.log

# 总线端口与波特率：UpperDmCan=can1（FD 1M/5M，达妙 DM4310/DM4340），
# DjiCan=can2（经典 CAN 1M，C620 esc1~4）。可用环境变量覆盖。
UPPER_DM_CAN="${UPPER_DM_CAN:-can1}"
DJI_CAN="${DJI_CAN:-can2}"

source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
export ACADOS_SOURCE_DIR="$HOME/myk/deps/acados-v0.6.0"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:$LD_LIBRARY_PATH"

# CAN：UpperDmCan 拉 FD（仲裁 1M / 数据 5M / 采样 75%），DjiCan 拉经典 CAN 1M
sudo -n ip link set "$UPPER_DM_CAN" down
sudo -n ip link set "$UPPER_DM_CAN" type can bitrate 1000000 sample-point 0.75 \
    dbitrate 5000000 dsample-point 0.75 fd on
sudo -n ip link set "$UPPER_DM_CAN" up
sudo -n ip link set "$DJI_CAN" down
sudo -n ip link set "$DJI_CAN" type can bitrate 1000000
sudo -n ip link set "$DJI_CAN" up

# 环境自检：LD_LIBRARY_PATH 必须含 engibot_interfaces，否则 dlopen 必挂
ld_count=$(echo "$LD_LIBRARY_PATH" | tr ':' '\n' | grep -c engibot_interfaces)
if [ "$ld_count" -eq 0 ]; then
    echo "[start_upper] 错误：LD_LIBRARY_PATH 缺少 engibot_interfaces" >&2
    exit 1
fi

case "${1:-}" in
    status)
        pgrep -af 'ros2_control_node|engibot_manager|gamepad_input' | sed 's/^/  /'
        ros2 control list_hardware_interfaces 2>/dev/null | head -30
        ;;
    stop)
        pkill -f 'ros2 launch engibot_upper' 2>/dev/null || true
        pkill -f ros2_control_node 2>/dev/null || true
        pkill -f engibot_manager 2>/dev/null || true
        pkill -f gamepad_input 2>/dev/null || true
        pkill -f gamepad_capture_linux 2>/dev/null || true
        pkill -f robot_state_publisher 2>/dev/null || true
        pkill -f 'controller_manager/spawner' 2>/dev/null || true
        pkill -f gamepad_monitor 2>/dev/null || true
        sleep 1
        echo "[start_upper] 已停止"
        ;;
    bg)
        nohup ros2 launch engibot_upper_bringup engibot_upper.launch.py \
            upper_dm_port:="$UPPER_DM_CAN" dji_port:="$DJI_CAN" \
            </dev/null > "$LOG" 2>&1 &
        echo "[start_upper] 后台启动中，日志 $LOG（进程 $!）"
        ;;
    *)
        exec ros2 launch engibot_upper_bringup engibot_upper.launch.py \
            upper_dm_port:="$UPPER_DM_CAN" dji_port:="$DJI_CAN"
        ;;
esac
