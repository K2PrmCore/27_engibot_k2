#!/usr/bin/env python3
"""FD 总线电机探测（不依赖 ROS，标准库 only）。

DM 电机在 FD 模式下：失能时不主动发帧；且只应答 FD 命令帧——classic 探针
（probe_chassis_can.py）对 FD 模式电机永远显示"无应答"，误报没电。本工具
用 FD+BRS 使能帧（零力矩使能）探测，结束自动补发失能帧恢复。

用法：
  python3 scripts/can/probe_fd.py            # 两总线已知 ID 使能探测
  python3 scripts/can/probe_fd.py sweep can1 # 全 ID 段 0x01..0x7F 扫描（未知 ID 排查）
  python3 scripts/can/probe_fd.py sweep can_dji  # 经典 CAN 总线扫描
"""

import socket
import struct
import sys
import time

EN = bytes.fromhex("FFFFFFFFFFFFFFFC")
DIS = bytes.fromhex("FFFFFFFFFFFFFFFD")
FDF, BRS = 0x04, 0x02
SOL_CAN_RAW = 1
CAN_RAW_FD_FRAMES = 5

TARGETS = {
    "can0": {
        0x01: "FL 驱动 DMS3519", 0x02: "RL 驱动", 0x03: "RR 驱动", 0x04: "FR 驱动",
        0x05: "FL 舵向 J3507", 0x06: "RL 舵向", 0x07: "RR 舵向", 0x08: "FR 舵向",
    },
    "can1": {
        0x01: "arm j1 J6248", 0x02: "arm j2 DM10010", 0x03: "arm j3 J8009",
        0x04: "arm j4 4310", 0x05: "arm j5 4310", 0x06: "arm j6 G6220",
        0x07: "arm effector J3507", 0x09: "gimbal_yaw DM8009",
        0x11: "gantry_y 4310", 0x12: "shooter_yaw 4310", 0x13: "shooter_pitch 4340",
    },
}


def fd_frame(can_id, payload, brs=True):
    flags = FDF | (BRS if brs else 0)
    return struct.pack("=I4B64s", can_id, len(payload), flags, 0, 0,
                       payload + bytes(64 - len(payload)))


def cl_frame(can_id, payload):
    return struct.pack("=IB3x8s", can_id, len(payload), payload)


def mksock(iface, fd=True):
    s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    if fd:
        s.setsockopt(SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
    s.bind((iface,))
    s.settimeout(0.02)
    return s


def master_of(sid):
    return 0x20 + (sid - 0x10) if sid >= 0x10 else 0x10 + sid


def probe_known(iface, ids):
    s = mksock(iface)
    seen = {}
    for frame in (EN, DIS):
        end = time.monotonic() + 2.5
        nxt = time.monotonic() + 0.1
        i = 0
        lst = list(ids)
        while time.monotonic() < end:
            now = time.monotonic()
            if i < len(lst) and now >= nxt:
                try:
                    s.send(fd_frame(lst[i], frame, True))
                    s.send(fd_frame(lst[i], frame, False))
                except OSError:
                    pass
                nxt = now + 0.15
                i += 1
            try:
                d = s.recv(72)
                cid = struct.unpack("=I", d[:4])[0] & 0x7FF
                fl = d[5]
                seen[(cid, "FD" if fl & FDF else "CL")] = seen.get((cid, "FD" if fl & FDF else "CL"), 0) + 1
            except socket.timeout:
                pass
    s.close()
    print(f"===== {iface} =====")
    for (cid, tag), n in sorted(seen.items()):
        print(f"  应答 0x{cid:03X} [{tag}]: {n} 帧")
    for sid, name in ids.items():
        m = master_of(sid)
        hit = sum(n for (c, _), n in seen.items() if c == m)
        print(f"  slave 0x{sid:02X} master 0x{m:02X} [{name}]: "
              + (f"应答 {hit} 帧" if hit else "无应答"))


def sweep(iface, max_id=0x7F, mode="FD"):
    s = mksock(iface, fd=(mode == "FD"))
    seen = {}
    end = time.monotonic() + max_id * 0.12 + 1.0
    nxt = time.monotonic() + 0.05
    i = 1
    sent = 0
    while time.monotonic() < end:
        now = time.monotonic()
        if i <= max_id and now >= nxt:
            try:
                s.send(fd_frame(i, EN) if mode == "FD" else cl_frame(i, EN))
                sent += 1
            except OSError:
                pass
            nxt = now + 0.12
            i += 1
        try:
            d = s.recv(80 if mode == "FD" else 16)
            cid = struct.unpack("=I", d[:4])[0] & 0x7FF
            tag = "FD" if (mode == "FD" and d[5] & FDF) else "CL"
            seen[(cid, tag)] = seen.get((cid, tag), 0) + 1
        except socket.timeout:
            pass
    for j in range(1, max_id + 1):
        try:
            s.send(fd_frame(j, DIS) if mode == "FD" else cl_frame(j, DIS))
        except OSError:
            pass
        time.sleep(0.005)
    s.close()
    print(f"== {iface} {mode} 扫描 0x01..0x{max_id:02X}（发送 {sent} 帧）==")
    for (cid, tag), n in sorted(seen.items()):
        print(f"  应答 0x{cid:03X} [{tag}]: {n} 帧")
    if not seen:
        print("  无人应答")


def main():
    args = sys.argv[1:]
    if args and args[0] == "sweep":
        iface = args[1] if len(args) > 1 else "can1"
        mode = "CL" if iface in ("can_dji",) else "FD"
        sweep(iface, 0x7F, mode)
    else:
        for iface, ids in TARGETS.items():
            probe_known(iface, ids)


if __name__ == "__main__":
    main()
