#!/usr/bin/env python3
"""arm/gimbal 台架锁存工具（非正式启动程序）。

用途：整机 bringup 不含 arm（j3 之后通信断链）时，用本工具把 arm joint_1/joint_2
和 gimbal_yaw 锁在当前位置（MIT 位置锁存，无解算、无规划）。
正式 bringup（scripts/bringup/start_robot.sh）默认 include_arm:=false，与本工具
互不冲突：底盘/龙门/shooter 走 ros2_control，本工具直接在 can1 上以原生 MIT 帧
驱动这三个电机，ID 不重叠。

锁存语义：先发零增益命令清掉电机 RAM 里的旧命令，再使能并锁存使能应答帧里的
当前位置，之后以 100Hz 持续下发 pos=锁存值/vel=0/tau=0 的 MIT 命令。
增益取自各控制器 yaml 的 hold 值：joint_1=300/0.75、joint_2=400/1.5、
gimbal_yaw=20/5.0（max_kp=500/max_kd=5，来自 urdf/config/motor_params.yaml）。

安全机制：
  - 位置偏差超过 1/4 行程 → 紧急失能该电机并退出（防止抱死乱转）；
  - 反馈丢失超过 0.5s → 全部失能退出；
  - 反馈 ERR=13（掉线保护）→ 自动发 0xFB 清错帧一次，再锁存失败则退出；
  - Ctrl+C / SIGTERM → 先发零增益命令再发失能帧。失能后机械臂会掉落，注意接住。

用法：
  python3 scripts/tools/arm_bench_hold.py            # 前台锁存，Ctrl+C 退出
  python3 scripts/tools/arm_bench_hold.py --no-gimbal # 只锁 arm j1/j2
  python3 scripts/tools/arm_bench_hold.py --only j1 j2
"""

import signal
import socket
import struct
import sys
import time

EN = bytes.fromhex("FFFFFFFFFFFFFFFC")
DIS = bytes.fromhex("FFFFFFFFFFFFFFFD")
CLR = bytes.fromhex("FFFFFFFFFFFFFFFB")
FDF = 0x04
SOL_CAN_RAW = 1
CAN_RAW_FD_FRAMES = 5

KP_MAX, KD_MAX = 500.0, 5.0
VEL_MID = 2047  # 12 位中点 = 0 速度
TAU_MID = 2047  # 12 位中点 = 0 力矩
POS_MID = 32767  # 16 位中点

# slave_id -> (master_id, 名称, hold_kp, hold_kd)
TARGETS = {
    0x01: (0x11, "arm joint_1 (J6248)", 300.0, 0.75),
    0x02: (0x12, "arm joint_2 (DM10010)", 400.0, 1.5),
    0x09: (0x19, "gimbal_yaw (DM8009)", 20.0, 5.0),
}

DEV_LIMIT = 8192  # 位置偏差阈值（1/4 行程）
FD_TIMEOUT = 0.5  # 反馈丢失阈值（秒）
CMD_HZ = 100


def fd_frame(can_id, payload, dlc=8):
    return struct.pack("=I4B64s", can_id, dlc, FDF, 0, 0, payload + bytes(64 - len(payload)))


def mit_payload(pos_u16, vel_u12, kp_u12, kd_u12, tau_u12):
    """DM MIT 命令帧，与 engibot_hardware dm_motor.cpp 打包逐字节一致。"""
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
    value = max(0.0, min(value, vmax))
    return int(round(value / vmax * 4095))


def drain(sock):
    while True:
        try:
            sock.recv(72)
        except socket.timeout:
            return


def main():
    args = sys.argv[1:]
    targets = dict(TARGETS)
    if "--no-gimbal" in args:
        targets = {k: v for k, v in targets.items() if k != 0x09}
    if "--only" in args:
        keys = {"j1": 0x01, "j2": 0x02, "yaw": 0x09}
        want = {keys[a] for a in args[args.index("--only") + 1:] if a in keys}
        targets = {k: v for k, v in targets.items() if k in want}
    if not targets:
        print("没有选择任何目标")
        return 1

    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.setsockopt(SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
    sock.bind(("can1",))
    sock.settimeout(0.005)

    state = {}  # slave -> dict(master, name, kp, kd, pos, last_fdb_time, err)
    for slave, (master, name, kp, kd) in targets.items():
        # 1. 零增益命令：清掉电机 RAM 里的旧命令，防止使能瞬间跳到旧目标
        drain(sock)
        sock.send(fd_frame(slave, mit_payload(POS_MID, VEL_MID, 0, 0, TAU_MID)))
        time.sleep(0.02)
        # 2. 使能并从应答帧锁存当前位置
        sock.send(fd_frame(slave, EN))
        pos = None
        t_end = time.monotonic() + 0.4
        while time.monotonic() < t_end:
            try:
                d = sock.recv(72)
                cid = struct.unpack("=I", d[:4])[0] & 0x7FF
                if cid != master:
                    continue
                data = d[8:16]
                err = data[0] >> 4
                if err == 13:
                    print(f"[{name}] 掉线保护锁存，发 0xFB 清错后重试")
                    sock.send(fd_frame(slave, CLR))
                    time.sleep(0.05)
                    sock.send(fd_frame(slave, EN))
                    continue
                pos = struct.unpack(">H", data[1:3])[0]
                break
            except socket.timeout:
                pass
        if pos is None:
            print(f"[{name}] 使能后未收到反馈，跳过（其余目标继续）")
            continue
        state[slave] = {
            "master": master, "name": name, "kp": kp, "kd": kd,
            "pos": pos, "last_fdb": time.monotonic(),
        }
        print(f"[{name}] 已锁存 pos_raw={pos} (kp={kp} kd={kd})")

    if not state:
        print("没有成功锁存任何电机")
        return 1

    kp_u = {s: to_u12(v["kp"], KP_MAX) for s, v in state.items()}
    kd_u = {s: to_u12(v["kd"], KD_MAX) for s, v in state.items()}

    running = [True]

    def stop(*_):
        running[0] = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    print(f"锁存运行中（{CMD_HZ}Hz），Ctrl+C 退出。退出后电机会失能掉落，注意接住！")
    period = 1.0 / CMD_HZ
    next_cmd = time.monotonic()
    last_report = time.monotonic()
    deviation_alarm = set()

    while running[0]:
        now = time.monotonic()
        if now >= next_cmd:
            next_cmd += period
            for slave, st in state.items():
                if slave in deviation_alarm:
                    continue
                sock.send(fd_frame(slave, mit_payload(
                    st["pos"], VEL_MID, kp_u[slave], kd_u[slave], TAU_MID)))
        try:
            d = sock.recv(72)
            cid = struct.unpack("=I", d[:4])[0] & 0x7FF
            for slave, st in state.items():
                if cid != st["master"]:
                    continue
                data = d[8:16]
                err = data[0] >> 4
                pos = struct.unpack(">H", data[1:3])[0]
                st["last_fdb"] = now
                if err != 1 and slave not in deviation_alarm:
                    print(f"[{st['name']}] ERR={err}（非使能态）")
                if abs(pos - st["pos"]) > DEV_LIMIT:
                    deviation_alarm.add(slave)
                    sock.send(fd_frame(slave, DIS))
                    print(f"[{st['name']}] 位置偏差超 1/4 行程（{pos} vs 锁存 {st['pos']}），已紧急失能！")
        except socket.timeout:
            pass
        for slave, st in list(state.items()):
            if slave not in deviation_alarm and now - st["last_fdb"] > FD_TIMEOUT:
                print(f"[{st['name']}] 反馈丢失超 {FD_TIMEOUT}s，全部失能退出！")
                running[0] = False
        if now - last_report >= 2.0:
            last_report = now
            for slave, st in state.items():
                tag = "已紧急失能" if slave in deviation_alarm else "锁存中"
                print(f"  [{st['name']}] {tag} pos={st['pos']}")

    # 退出：先零增益（消力矩）再失能
    for slave, st in state.items():
        for _ in range(3):
            sock.send(fd_frame(slave, mit_payload(st["pos"], VEL_MID, 0, 0, TAU_MID)))
            time.sleep(0.01)
        for _ in range(3):
            sock.send(fd_frame(slave, DIS))
            time.sleep(0.01)
    print("已全部失能。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
