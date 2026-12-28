#!/usr/bin/env python3
"""arm/gimbal 台架锁存工具（非正式启动程序）。

用途：整机 bringup 不含 arm（j3 之后通信断链）时，把 arm joint_1/joint_2 和
gimbal_yaw 锁在当前位置（MIT 位置锁存，无解算、无规划），直接在 CAN 总线上
以原生 MIT 帧驱动，与 ros2_control 通道互斥（启动前自动检测，防总线打架）。

增益/上限全部从仓库配置读取，不在此处硬编码：
  - hold 增益：arm_controller.yaml 的 hold_kp/hold_kd[0..1]（joint_1/2）、
    gimbal_controller.yaml 的 hold_kp/hold_kd[0]（yaw）；
  - MIT 编码上限 max_kp/max_kd：urdf/config/motor_params.yaml 按电机型号。
  任何一项读取失败时退回内置默认值并告警，行为与旧版脚本一致。

锁存语义：先发零增益命令清掉电机 RAM 旧命令，再使能并锁存应答帧里的当前
位置（原始 16 位码值，正反打包换算自抵消），之后以固定频率持续下发
pos=锁存值/vel=0/tau=0 的 MIT 命令。

安全机制：
  - 检测到整机 bringup 在跑 → 拒绝启动（--force 跳过）；
  - 位置偏差超过 1/4 行程 → 紧急失能该电机并停止对其发送；
  - 任一电机反馈丢失超过 0.5s → 全部失能退出；
  - 使能阶段遇 ERR=13（掉线保护）→ 发 0xFB 清错帧后重使能一次；
  - Ctrl+C / SIGTERM → 先发零增益命令再发失能帧。失能后机械臂会掉落，注意接住。

用法：
  python3 scripts/tools/arm_bench_hold.py               # 前台锁存，Ctrl+C 退出
  python3 scripts/tools/arm_bench_hold.py --no-gimbal   # 只锁 arm j1/j2
  python3 scripts/tools/arm_bench_hold.py --only j1 yaw # 任选目标子集
"""

import argparse
import signal
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
MOTOR_PARAMS = REPO_ROOT / "src/Description/engibot_description/urdf/config/motor_params.yaml"
ARM_CONFIG = REPO_ROOT / "src/Controller/arm/arm_controller/config/arm_controller.yaml"
GIMBAL_CONFIG = REPO_ROOT / "src/Controller/gimbal/gimbal_controller/config/gimbal_controller.yaml"

CANFD_FLAGS = 0x05  # CANFD_FDF | CANFD_BRS，与 engibot_hardware 驱动发出的帧标志一致
# 注意：SOL_CAN_RAW/CAN_RAW_FD_FRAMES 必须用 socket 模块常量（SOL_CAN_RAW=101），
# 不能手写 1/5 —— setsockopt(1,5,1) 是 SOL_SOCKET 层的 SO_DONTROUTE，FD 帧开关并未打开。

VEL_MID = 2047   # 12 位速度中点 = 0
TAU_MID = 2047   # 12 位力矩中点 = 0
POS_MID = 32767  # 16 位位置中点

ERR_LOCKED = 13  # 掉线保护锁存（0xD 开头）
DEV_LIMIT = 8192         # 位置偏差阈值（原始码值 1/4 半程）
FDB_TIMEOUT = 0.5        # 反馈丢失阈值（秒）
DEFAULT_RATE = 100       # MIT 命令频率（Hz）

EN = bytes.fromhex("FFFFFFFFFFFFFFFC")
DIS = bytes.fromhex("FFFFFFFFFFFFFFFD")
CLR = bytes.fromhex("FFFFFFFFFFFFFFFB")

# (键名, slave, master, 显示名, 电机型号, 增益来源)
# 增益来源：('arm', joint 序号) → arm hold_kp/kd[idx]；('gimbal', 0) → gimbal hold_kp/kd[0]。
TARGETS = [
    ("j1",  0x01, 0x11, "arm joint_1",  "DM-J6248P-2EC", ("arm", 0)),
    ("j2",  0x02, 0x12, "arm joint_2",  "DM10010",       ("arm", 1)),
    ("yaw", 0x09, 0x19, "gimbal_yaw",   "DM8009",        ("gimbal", 0)),
]
DEFAULT_LIMITS = (500.0, 5.0)   # max_kp / max_kd 兜底
DEFAULT_GAINS = {               # 增益兜底（与配置文件当前值一致）
    "arm": ([300.0, 400.0], [0.75, 1.5]),
    "gimbal": ([20.0], [5.0]),
}


def load_limits():
    """motor_params.yaml → {型号: (max_kp, max_kd)}，失败退回默认并告警。"""
    limits = {}
    try:
        data = yaml.safe_load(MOTOR_PARAMS.read_text())["DM_MOTOR"]
        for mtype, entry in data.items():
            if entry and "max_kp" in entry:
                limits[mtype] = (float(entry["max_kp"]), float(entry.get("max_kd", DEFAULT_LIMITS[1])))
    except Exception as exc:
        print(f"[配置] motor_params.yaml 读取失败（{exc}），max_kp/max_kd 用默认值")
    return limits


def load_gains():
    """arm/gimbal 控制器 yaml → {机构: (hold_kp 列表, hold_kd 列表)}，失败退回默认并告警。"""
    gains = {}
    for key, path in (("arm", ARM_CONFIG), ("gimbal", GIMBAL_CONFIG)):
        try:
            data = yaml.safe_load(path.read_text())
            params = next(iter(data.values()))["ros__parameters"]
            gains[key] = ([float(v) for v in params["hold_kp"]],
                          [float(v) for v in params["hold_kd"]])
        except Exception as exc:
            print(f"[配置] {path.name} 读取失败（{exc}），{key} hold 增益用默认值")
    return gains


def fd_frame(can_id, payload):
    """组装 CAN FD 帧（DLC=8，BRS 置位），MIT 打包与 dm_motor.cpp 逐字节一致。"""
    return struct.pack("=I4B64s", can_id, 8, CANFD_FLAGS, 0, 0, payload + bytes(64 - len(payload)))


def mit_payload(pos_u16, vel_u12, kp_u12, kd_u12, tau_u12):
    return bytes([
        (pos_u16 >> 8) & 0xFF,
        pos_u16 & 0xFF,
        (vel_u12 >> 4) & 0xFF,
        ((vel_u12 & 0x0F) << 4) | ((kp_u12 >> 8) & 0x0F),
        kp_u12 & 0xFF,
        (kd_u12 >> 4) & 0xFF,
        ((kd_u12 & 0x0F) << 4) | ((tau_u12 >> 8) & 0x0F),
        tau_u12 & 0xFF,
    ])


def to_u12(value, vmax):
    return int(round(max(0.0, min(value, vmax)) / vmax * 4095))


def bringup_running():
    """整机 bringup 在跑时返回进程描述，否则 None。"""
    try:
        out = subprocess.run(
            ["pgrep", "-af", "ros2_control_node|ros2 launch"],
            capture_output=True, text=True, timeout=5,
        ).stdout.strip()
        return out.splitlines()[0] if out else None
    except Exception:
        return None


class HoldMotor:
    """单电机锁存状态机：使能锁存 → 周期 MIT 保持 → 看门狗 → 失能。"""

    def __init__(self, spec, gains, limits):
        key, slave, master, name, mtype, gain_src = spec
        self.key, self.slave, self.master, self.name = key, slave, master, name
        src_kind, idx = gain_src
        kp_list, kd_list = gains.get(src_kind, DEFAULT_GAINS[src_kind])
        self.kp = kp_list[idx] if idx < len(kp_list) else DEFAULT_GAINS[src_kind][0][idx]
        self.kd = kd_list[idx] if idx < len(kd_list) else DEFAULT_GAINS[src_kind][1][idx]
        self.max_kp, self.max_kd = limits.get(mtype, DEFAULT_LIMITS)
        self.kp_u = to_u12(self.kp, self.max_kp)
        self.kd_u = to_u12(self.kd, self.max_kd)
        self.pos = None            # 锁存的原始位置码值
        self.latched = False
        self.disabled = False      # 紧急失能后停止下发
        self.last_fdb = None
        self.last_err = None

    def mit_hold(self):
        return mit_payload(self.pos, VEL_MID, self.kp_u, self.kd_u, TAU_MID)

    def mit_zero(self):
        return mit_payload(self.pos, VEL_MID, 0, 0, TAU_MID)


class BenchHolder:
    def __init__(self, motors, interface, rate):
        self.motors = {m.slave: m for m in motors}
        self.rate = rate
        sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        sock.bind((interface,))
        sock.settimeout(0.005)
        self.sock = sock

    def send(self, can_id, payload):
        self.sock.send(fd_frame(can_id, payload))

    def poll_feedback(self):
        """读一帧反馈，更新对应电机的位置/ERR/心跳。返回处理到的电机或 None。"""
        try:
            raw = self.sock.recv(72)
        except socket.timeout:
            return None
        cid = struct.unpack("=I", raw[:4])[0] & 0x7FF
        motor = self.motors.get(cid)
        if motor is None:
            return None
        data = raw[8:16]
        err = data[0] >> 4
        pos = struct.unpack(">H", data[1:3])[0]
        motor.last_fdb = time.monotonic()
        if err != motor.last_err:
            print(f"[{motor.name}] ERR {motor.last_err} -> {err}")
            motor.last_err = err
        if motor.latched and not motor.disabled and abs(pos - motor.pos) > DEV_LIMIT:
            motor.disabled = True
            self.send(motor.slave, DIS)
            print(f"[{motor.name}] 位置偏差超 1/4 半程（{pos} vs 锁存 {motor.pos}），已紧急失能！")
        return motor

    def enable_and_latch(self, motor):
        """零增益清旧命令 → 使能 → 从应答帧锁存当前位置。ERR=13 清错重试一次。
        使能帧低频重发（0.15s 间隔、至多 4 帧）：电机不应答时高频重发会把
        CAN 发送队列灌满，拖死整个适配器（2026-12-28 实车踩坑）。"""
        self.send(motor.slave, mit_payload(POS_MID, VEL_MID, 0, 0, TAU_MID))
        time.sleep(0.02)
        cleared = False
        deadline = time.monotonic() + 0.6
        next_en = time.monotonic()
        en_count = 0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_en and en_count < 4:
                self.send(motor.slave, EN)
                en_count += 1
                next_en = now + 0.15
            try:
                raw = self.sock.recv(72)
            except socket.timeout:
                time.sleep(0.01)
                continue
            cid = struct.unpack("=I", raw[:4])[0] & 0x7FF
            if cid != motor.master:
                continue
            err = raw[8] >> 4
            if err == ERR_LOCKED and not cleared:
                print(f"[{motor.name}] 掉线保护锁存，发 0xFB 清错后重试")
                self.send(motor.slave, CLR)
                time.sleep(0.05)
                cleared = True
                continue
            motor.pos = struct.unpack(">H", raw[9:11])[0]
            motor.latched = True
            motor.last_fdb = time.monotonic()
            motor.last_err = err
            print(f"[{motor.name}] 已锁存 pos_raw={motor.pos} "
                  f"(kp={motor.kp}/{motor.max_kp} kd={motor.kd}/{motor.max_kd})")
            return True
        print(f"[{motor.name}] 使能后未收到反馈，跳过（其余目标继续）")
        return False

    def run(self, running):
        period = 1.0 / self.rate
        next_cmd = time.monotonic()
        last_report = time.monotonic()
        while running[0]:
            now = time.monotonic()
            if now >= next_cmd:
                next_cmd += period
                for m in self.motors.values():
                    if m.latched and not m.disabled:
                        self.send(m.slave, m.mit_hold())
            self.poll_feedback()
            for m in self.motors.values():
                if m.latched and not m.disabled and \
                        time.monotonic() - m.last_fdb > FDB_TIMEOUT:
                    print(f"[{m.name}] 反馈丢失超 {FDB_TIMEOUT}s，全部失能退出！")
                    running[0] = False
            if now - last_report >= 2.0:
                last_report = now
                for m in self.motors.values():
                    if not m.latched:
                        continue
                    tag = "已紧急失能" if m.disabled else "锁存中"
                    print(f"  [{m.name}] {tag} pos={m.pos}")
            time.sleep(0.001)

    def shutdown(self):
        """先零增益消力矩，再失能。紧急失能过的电机不再重复发。"""
        for m in self.motors.values():
            if not m.latched or m.disabled:
                continue
            for _ in range(3):
                self.send(m.slave, m.mit_zero())
                time.sleep(0.01)
            for _ in range(3):
                self.send(m.slave, DIS)
                time.sleep(0.01)
        print("已全部失能。")


def parse_args():
    parser = argparse.ArgumentParser(description="arm/gimbal 台架 MIT 位置锁存")
    parser.add_argument("--no-gimbal", action="store_true", help="只锁 arm j1/j2")
    parser.add_argument("--only", nargs="+", choices=[t[0] for t in TARGETS],
                        metavar="j1|j2|yaw", help="任选目标子集")
    parser.add_argument("--interface", default="can1", help="CAN FD 接口（默认 can1）")
    parser.add_argument("--rate", type=int, default=DEFAULT_RATE, help="MIT 命令频率 Hz")
    parser.add_argument("--force", action="store_true", help="跳过 bringup 冲突检测")
    return parser.parse_args()


def main():
    args = parse_args()
    targets = TARGETS
    if args.no_gimbal:
        targets = [t for t in targets if t[0] != "yaw"]
    if args.only:
        wanted = set(args.only)
        targets = [t for t in targets if t[0] in wanted]
    if not targets:
        print("没有选择任何目标")
        return 1

    hit = bringup_running()
    if hit and not args.force:
        print(f"检测到整机 bringup 在跑（{hit}），会与本工具在总线上打架。\n"
              "先 stop 再运行本工具；确要并行加 --force。")
        return 1

    limits = load_limits()
    gains = load_gains()
    motors = [HoldMotor(spec, gains, limits) for spec in targets]

    holder = BenchHolder(motors, args.interface, args.rate)
    latched = [m for m in motors if holder.enable_and_latch(m)]
    if not latched:
        print("没有成功锁存任何电机")
        return 1

    running = [True]
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: running.__setitem__(0, False))

    print(f"锁存运行中（{args.rate}Hz，{args.interface}），Ctrl+C 退出。退出后电机会失能掉落，注意接住！")
    try:
        holder.run(running)
    finally:
        holder.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
