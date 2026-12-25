#!/usr/bin/env bash
# 板端 CAN 初始化（自 frog 2027_engibot-jeston/scripts/gantry_init_can.bash 迁移）
# 拓扑与命名固定为：板载 tcan4x5x -> can_board；
#   can0=底盘(DM-USB2FDCAN 双通道 ch0, FD 1M/5M)、
#   can1=上装 DM(双通道 ch1, FD 1M/5M：gantry_y + shooter pitch/yaw + arm/gimbal 预留)、
#   can_dji=DJI 经典 CAN(单通道适配器, 1M：gantry_x + 3 发射电机)。
# 用法：sudo bash scripts/can/init_can.sh
#
# 当前拓扑：
#   DM-USB2FDCAN 双通道适配器（一个 USB interface 下注册 2 个 netdev）
#       固件 channel 0 -> can0     ：底盘 8 个达妙电机总线，CAN-FD 1M/5M
#       固件 channel 1 -> can1     ：龙门架 3 个、机械臂 7 个、云台 1 个，达妙电机总线，CAN-FD 1M/5M
#   DM-USB2FDCAN 单通道适配器（一个 USB interface 下注册 1 个 netdev）
#       -> can_dji                 ：龙门架 1 个、发射头 3 个，大疆电机总线，经典 CAN 1M
#
# 两个适配器都是 vid:pid 1d50:606f，canN 名字和 USB 口位置可能每次上电都变，
# 因此这里按“每个 USB interface 下有几个 CAN netdev”来识别：
#   2 个 -> 双通道适配器；1 个 -> 单通道适配器。
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
  echo "ERROR: run as root: sudo bash $0" >&2
  exit 1
fi

can_ready_timeout_sec="${ENGIBOT_CAN_READY_TIMEOUT_SEC:-5}"
can_ready_poll_sec="${ENGIBOT_CAN_READY_POLL_SEC:-0.05}"

driver_of() {
  local n="$1"
  basename "$(readlink -f "/sys/class/net/$n/device/driver" 2>/dev/null || true)"
}

is_can() {
  [[ -e "/sys/class/net/$1" ]]
}

wait_can_ready() {
  local interface="$1"
  local start_seconds="${SECONDS}"
  local carrier=""
  local operstate=""

  while ((SECONDS - start_seconds < can_ready_timeout_sec)); do
    if [[ -r "/sys/class/net/${interface}/carrier" ]]; then
      carrier="$(<"/sys/class/net/${interface}/carrier")"
    else
      carrier="unavailable"
    fi
    if [[ -r "/sys/class/net/${interface}/operstate" ]]; then
      operstate="$(<"/sys/class/net/${interface}/operstate")"
    else
      operstate="unavailable"
    fi
    if [[ "${carrier}" == "1" && "${operstate}" == "up" ]]; then
      echo "${interface}: link ready (carrier=${carrier}, operstate=${operstate})"
      return 0
    fi
    sleep "${can_ready_poll_sec}"
  done

  echo "ERROR: ${interface} did not become link-ready within ${can_ready_timeout_sec}s " \
    "(carrier=${carrier:-unknown}, operstate=${operstate:-unknown})" >&2
  ip -details -statistics link show "${interface}" >&2 || true
  return 1
}

configure_can_fd() {
  local interface="$1"

  ip link set "${interface}" down
  ip link set "${interface}" type can \
    bitrate 1000000 \
    sample-point 0.75 \
    dbitrate 5000000 \
    restart-ms 100 \
    fd on
  ip link set "${interface}" txqueuelen 1000
  ip link set "${interface}" up
  wait_can_ready "${interface}"
  ip -details -statistics link show "${interface}"
}

configure_can_classic() {
  local interface="$1"

  ip link set "${interface}" down
  ip link set "${interface}" type can \
    bitrate 1000000 \
    sample-point 0.75 \
    restart-ms 100 \
    fd off
  ip link set "${interface}" txqueuelen 1000
  ip link set "${interface}" up
  wait_can_ready "${interface}"
  ip -details -statistics link show "${interface}"
}

move_aside() {
  local name="$1"
  local idx=0
  ip link set "${name}" down || true
  while is_can "c_$$_${idx}"; do
    idx=$((idx + 1))
  done
  ip link set "${name}" name "c_$$_${idx}"
  echo "moved unrelated '${name}' -> 'c_$$_${idx}'"
}

shopt -s nullglob

# ---------- 1. 板载 tcan4x5x 改名，腾出 can0/can1 ----------
for i in /sys/class/net/can*; do
  n=$(basename "$i")
  [ "$(driver_of "$n")" = "tcan4x5x" ] || continue
  if ! is_can can_board; then
    ip link set "$n" down || true
    ip link set "$n" name can_board || true
    echo "onboard: $n -> can_board"
  fi
done

# ---------- 2. 找所有 gs_usb 接口，按 USB interface 分组 ----------
gsusb=()
for i in /sys/class/net/can*; do
  n=$(basename "$i")
  [ "$(driver_of "$n")" = "gs_usb" ] || continue
  gsusb+=("$n")
done

if [ "${#gsusb[@]}" -eq 0 ]; then
  echo "ERROR: no gs_usb CAN interfaces found; check both USB-CAN adapters" >&2
  exit 1
fi

declare -A members_of=()
for n in "${gsusb[@]}"; do
  parent=$(readlink -f "/sys/class/net/$n/device" 2>/dev/null || true)
  parent=${parent:-unknown:$n}
  members_of["$parent"]="${members_of[$parent]:-} $n"
done

dual_members=""
single_member=""
for parent in "${!members_of[@]}"; do
  read -r -a members <<< "${members_of[$parent]}"
  case ${#members[@]} in
    2)
      if [ -n "$dual_members" ]; then
        echo "ERROR: more than one gs_usb adapter exposes 2 CAN channels" >&2
        exit 1
      fi
      dual_members="${members[*]}"
      ;;
    1)
      if [ -n "$single_member" ]; then
        echo "ERROR: more than one gs_usb adapter exposes 1 CAN channel" >&2
        exit 1
      fi
      single_member="${members[0]}"
      ;;
    *)
      echo "ERROR: gs_usb adapter '${parent}' exposes ${#members[@]} CAN channel(s); " \
        "expected one 2-channel adapter and one 1-channel adapter" >&2
      exit 1
      ;;
  esac
done

if [ -z "$dual_members" ] || [ -z "$single_member" ]; then
  echo "ERROR: expected one 2-channel and one 1-channel gs_usb adapter" >&2
  echo "       found gs_usb interfaces: ${gsusb[*]}" >&2
  exit 1
fi

# 同一适配器内按 ifindex 排序：第一个是固件 channel 0
mapfile -t dual < <(
  for n in $dual_members; do
    printf '%s %s\n' "$(cat "/sys/class/net/$n/ifindex")" "$n"
  done | sort -n | awk '{print $2}'
)

chassis_if="${dual[0]}"      # 双通道 channel 0 -> can0（底盘）
gantry_arm_if="${dual[1]}"   # 双通道 channel 1 -> can1（龙门架+机械臂+云台）
dji_if="$single_member"      # 单通道 -> can_dji（大疆）

# ---------- 3. 统一改名 ----------
if [ "$chassis_if" != can0 ] || [ "$gantry_arm_if" != can1 ] || [ "$dji_if" != can_dji ]; then
  # 目标名如果被非 gs_usb 接口占用，先挪走
  for target in can0 can1 can_dji; do
    if is_can "$target"; then
      owned=false
      for n in "${gsusb[@]}"; do
        if [ "$n" = "$target" ]; then
          owned=true
          break
        fi
      done
      if [ "$owned" = false ]; then
        move_aside "$target"
      fi
    fi
  done

  # 先把所有 gs_usb 接口挪到空闲临时名，避免改名过程互相占名
  declare -A tmp_name=()
  tmp_index=0
  for n in "${gsusb[@]}"; do
    ip link set "$n" down || true
    while is_can "can_tmp${tmp_index}"; do
      tmp_index=$((tmp_index + 1))
    done
    ip link set "$n" name "can_tmp${tmp_index}"
    tmp_name["$n"]="can_tmp${tmp_index}"
    tmp_index=$((tmp_index + 1))
  done

  ip link set "${tmp_name[$chassis_if]}" name can0
  ip link set "${tmp_name[$gantry_arm_if]}" name can1
  ip link set "${tmp_name[$dji_if]}" name can_dji
fi

echo "can0    <- ${chassis_if} (dual adapter channel 0, chassis FD)"
echo "can1    <- ${gantry_arm_if} (dual adapter channel 1, gantry/arm/gimbal FD)"
echo "can_dji <- ${dji_if} (single adapter, DJI classic)"

# ---------- 4. 校验驱动 ----------
for n in can0 can1 can_dji; do
  d=$(driver_of "$n")
  if [ "$d" != "gs_usb" ]; then
    echo "ERROR: $n uses '${d}', expected gs_usb" >&2
    exit 1
  fi
done

# ---------- 5. 配置 ----------
configure_can_fd can0         # 底盘 8 个达妙电机
configure_can_fd can1         # 龙门架 3 + 机械臂 7 + 云台 1 达妙电机
configure_can_classic can_dji # 大疆 4 个电机

echo "done."