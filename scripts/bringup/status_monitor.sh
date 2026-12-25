#!/usr/bin/env bash
# 终端实时状态监视（Manager 场景/授权 + 控制命令 + 手柄输入 + 关节反馈）
# 用法：./scripts/bringup/status_monitor.sh   （Ctrl+C 退出监视器，不影响已启动的 bringup）
set -e
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
exec python3 "$WS_DIR/scripts/tools/status_monitor.py" "$@"
