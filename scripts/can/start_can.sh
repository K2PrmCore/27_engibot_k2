#!/usr/bin/env bash
# USB-CAN-FD 适配器（DM-USB2FDCAN，gs_usb 双通道）探查与启动。
# 接口识别：板载 tcan4x5x 只占 can0；适配器双通道按插入顺序注册（本机为 can1/can2，
# 父设备 /sys/class/net/canX/device 指向 usb 总线）。本脚本自动挑第一个 USB-CAN 接口，
# 也可显式指定。比特率：仲裁 1M / 数据 5M，FD 开。
# 用法：
#   ./scripts/can/start_can.sh status          # 列出所有 can 接口及其父设备，标注 USB 适配器通道
#   ./scripts/can/start_can.sh up [iface]      # 配置比特率并拉起（默认自动识别的第一个 USB-CAN）
#   ./scripts/can/start_can.sh probe [iface]   # 嗅探 3 秒，看电机报文与错误计数
#   ./scripts/can/start_can.sh down [iface]    # 拉下指定接口（板载 can0 也可用它拉下）

BITRATE=1000000
DBITRATE=5000000
RESTART_MS=100

info() { echo "[start_can] $*"; }
die()  { echo "[start_can] 错误：$*" >&2; exit 1; }

root_or_die() { sudo -n true 2>/dev/null || die "需要 root：请用 sudo ./scripts/can/start_can.sh $*"; }

exists() { ip link show "$1" >/dev/null 2>&1; }

is_usb_can() {
    local dev
    dev=$(readlink -f "/sys/class/net/$1/device" 2>/dev/null) || return 1
    # USB 接口绝对路径形如 .../usb1/1-1/1-1.4/1-1.4:1.0；板载 SPI 路径无 /usbN/ 段
    case "$dev" in */usb[0-9]/*) return 0 ;; *) return 1 ;; esac
}

usb_can_ifaces() {
    local c
    for c in $(ls /sys/class/net/ 2>/dev/null | grep -E '^can[0-9]+$' | sort -V); do
        is_usb_can "$c" && echo "$c"
    done
}

default_iface() {
    local first
    first=$(usb_can_ifaces | head -1)
    [ -n "$first" ] || die "没找到 USB-CAN 接口（适配器没插？跑 ./scripts/can/start_can.sh status 看）"
    echo "$first"
}

resolve_iface() {
    if [ -n "${1:-}" ]; then
        exists "$1" || die "接口 $1 不存在"
        echo "$1"
    else
        default_iface
    fi
}

require_iface() {
    IFACE=$(resolve_iface "$@")
    [ -n "$IFACE" ] || exit 1
}

status() {
    info "全部 can 接口（USB=适配器通道 / SPI=板载 tcan4x5x）："
    local c kind
    for c in $(ls /sys/class/net/ 2>/dev/null | grep -E '^can[0-9]+$' | sort -V); do
        if is_usb_can "$c"; then kind="USB 适配器"; else kind="板载 SPI"; fi
        local state
        state=$(ip -br link show "$c" | awk '{print $2}')
        printf "  %-6s %-6s %s\n" "$c" "$state" "$kind"
    done
    info "USB-CAN 自动识别结果：$(usb_can_ifaces | tr '\n' ' ')"
}

up() {
    require_iface "$@" || return 1
    root_or_die up
    sudo ip link set "$IFACE" down
    if ! sudo ip link set "$IFACE" type can bitrate "$BITRATE" dbitrate "$DBITRATE" fd on; then
        die "$IFACE 比特率配置失败"
    fi
    sudo ip link set "$IFACE" type can restart-ms "$RESTART_MS"
    sudo ip link set "$IFACE" up
    sleep 0.5
    ip -details link show "$IFACE" | grep -E 'state|bitrate' | head -4 | sed 's/^/  /'
    info "$IFACE 已拉起：仲裁 ${BITRATE} / 数据 ${DBITRATE} / FD on"
}

down() {
    require_iface "$@" || return 1
    root_or_die down
    sudo ip link set "$IFACE" down
    info "$IFACE 已拉下"
}

probe() {
    require_iface "$@" || return 1
    exists "$IFACE" || die "$IFACE 不存在"
    ip -br link show "$IFACE" | grep -q UP || die "$IFACE 未拉起，先 ./scripts/can/start_can.sh up $IFACE"
    info "嗅探 $IFACE 3 秒（对应通道接了底盘且上电才有帧）…"
    local frames
    frames=$(timeout 3 candump -n 200 "$IFACE" 2>/dev/null | tee /tmp/candump_last.txt | wc -l)
    if [ "$frames" -gt 0 ]; then
        info "收到 $frames 帧（完整记录 /tmp/candump_last.txt），前 5 帧："
        head -5 /tmp/candump_last.txt | sed 's/^/  /'
    else
        info "3 秒无帧——总线安静。可能原因：底盘没接这个通道（试试另一通道）/ 未上电 / H、L 接反 / 终端电阻缺失"
    fi
    echo "---- 错误/流量统计 ----"
    ip -s -s link show "$IFACE" | tail -8 | sed 's/^/  /'
}

case "${1:-}" in
    status) status ;;
    up)     shift; up "$@" ;;
    down)   shift; down "$@" ;;
    probe)  shift; probe "$@" ;;
    *)      echo "用法：./scripts/can/start_can.sh [status|up|probe|down] [iface]"; exit 1 ;;
esac
