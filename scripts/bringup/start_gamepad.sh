#!/usr/bin/env bash
# 手柄接收链路一键脚本：gamepad_input 节点 + joydev UDP 采集器（+ 可选实时监视器）。
# 数据流：/dev/input/js0 -> gamepad_capture_linux (EGPB UDP 127.0.0.1:9876)
#        -> gamepad_input 节点 -> /input/gamepad/raw (InputState)
# 用法：
#   ./scripts/bringup/start_gamepad.sh              # 启动链路并进入实时监视器（Ctrl+C 只退监视器，链路保留）
#   ./scripts/bringup/start_gamepad.sh --no-monitor # 只启动链路后返回（适合后台/开机自启）
#   ./scripts/bringup/start_gamepad.sh --status     # 查看运行状态
#   ./scripts/bringup/start_gamepad.sh --stop       # 停止链路和监视器
#   ./scripts/bringup/start_gamepad.sh --restart    # 重启链路（不进监视器）

# 注意：不要用 set -u——colcon 生成的 ROS setup.bash 在 nounset 下会报 unbound
# variable 并静默终止本脚本。
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
TOOLS="$WS_DIR/install/engibot_input/share/engibot_input/gamepad_tools"
CAPTURE="$TOOLS/gamepad_capture_linux.py"
MONITOR="$TOOLS/gamepad_monitor.py"
NODE_LOG="$WS_DIR/log/gamepad_input.log"
CAP_LOG="$WS_DIR/log/gamepad_capture.log"
PORT=9876
PROC_PAT='gamepad_input|gamepad_capture_linux'

info() { echo "[start_gamepad] $*"; }
die()  { echo "[start_gamepad] 错误：$*" >&2; exit 1; }

source_env() {
    [ -e /opt/ros/humble/setup.bash ] || die "找不到 /opt/ros/humble/setup.bash"
    [ -e "$WS_DIR/install/setup.bash" ] || die "install/setup.bash 不存在，先 colcon build"
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
    # install/ 里部分旧包缺 local_setup.bash，source 时会刷 "not found" 告警，过滤之
    # shellcheck disable=SC1091
    source "$WS_DIR/install/setup.bash" 2> >(grep -v 'not found:' >&2)
}

is_running() { pgrep -f "$PROC_PAT" >/dev/null 2>&1; }

stop_all() {
    pkill -f "$PROC_PAT" 2>/dev/null
    pkill -f gamepad_monitor 2>/dev/null
    sleep 0.5
    if is_running; then
        die "仍有残留进程，请 pgrep -af gamepad 手动检查"
    fi
    info "链路已停止"
}

status() {
    if is_running; then
        info "运行中："
        pgrep -af "$PROC_PAT" | sed 's/^/  /'
    else
        info "未运行"
    fi
}

start_chain() {
    source_env
    [ -e "$CAPTURE" ] || die "缺 $CAPTURE，先 colcon build"
    mkdir -p "$WS_DIR/log"
    if is_running; then
        info "链路已在运行；重启请用 --restart，停止请用 --stop"
        exit 0
    fi
    nohup ros2 run engibot_input gamepad_input --ros-args \
        -p bind_address:=127.0.0.1 -p port:=$PORT >"$NODE_LOG" 2>&1 </dev/null &
    sleep 1
    nohup python3 "$CAPTURE" --target 127.0.0.1 --port $PORT >"$CAP_LOG" 2>&1 </dev/null &
    sleep 2
    is_running || die "启动失败，查看 $NODE_LOG / $CAP_LOG"
    if timeout 5 ros2 topic echo /input/gamepad/raw --once --field is_online >/dev/null 2>&1; then
        info "链路已启动：js0 -> UDP 127.0.0.1:$PORT -> /input/gamepad/raw（话题正常）"
    else
        info "进程已起但话题未确认，查看 $NODE_LOG / $CAP_LOG"
    fi
    info "日志：$NODE_LOG / $CAP_LOG"
}

usage() {
    cat <<'EOF'
手柄接收链路一键脚本（js0 -> UDP 9876 -> /input/gamepad/raw）
  ./scripts/bringup/start_gamepad.sh              启动链路 + 进入实时监视器（Ctrl+C 只退监视器，链路保留）
  ./scripts/bringup/start_gamepad.sh --no-monitor 只后台启动（适合自启/脚本调用）
  ./scripts/bringup/start_gamepad.sh --status     查状态
  ./scripts/bringup/start_gamepad.sh --stop       全停（含监视器）
  ./scripts/bringup/start_gamepad.sh --restart    重启链路
  ./scripts/bringup/start_gamepad.sh --help       显示本帮助
详细说明见同目录 start_gamepad.md
EOF
}

case "${1:-}" in
    --stop)     stop_all ;;
    --status)   status ;;
    --restart)  stop_all; start_chain ;;
    --no-monitor) start_chain ;;
    --help|-h)  usage ;;
    "")         start_chain; exec python3 "$MONITOR" ;;
    *)          usage >&2; die "未知参数：$1" ;;
esac
