#!/usr/bin/env python3
"""单通道适配器全波特率使能探测：每个波特率下以 经典 + FD(无BRS) + FD(BRS) 三种
格式向 0x01..0x08 发使能帧，过滤自发 ID（0x01..0x08），报告真实应答。
结束发失能帧恢复。用法：python3 scripts/can/sweep_single.py [iface] [波特率列表逗号分隔]
"""
import socket
import struct
import subprocess
import sys
import time

ENABLE_FRAME = bytes.fromhex("FFFFFFFFFFFFFFFC")
DISABLE_FRAME = bytes.fromhex("FFFFFFFFFFFFFFFD")
CANFD_FDF = 0x04
CANFD_BRS = 0x02
SOL_CAN_RAW = 1
CAN_RAW_FD_FRAMES = 5
DEFAULT_BITRATES = [1000000, 500000, 250000, 800000, 400000, 125000]


def can_iface_up(iface, bitrate):
    subprocess.run(["sudo", "-n", "ip", "link", "set", iface, "down"], check=False)
    cmd = ["sudo", "-n", "ip", "link", "set", iface, "type", "can",
           "bitrate", str(bitrate), "sample-point", "0.75",
           "dbitrate", "5000000", "dsample-point", "0.75", "fd", "on"]
    result = subprocess.run(cmd, capture_output=True)
    if result.returncode != 0:
        return False
    return subprocess.run(["sudo", "-n", "ip", "link", "set", iface, "up"]).returncode == 0


def open_fd_sock(iface):
    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
    sock.bind((iface,))
    sock.settimeout(0.02)
    return sock


def classic_frame(can_id, payload):
    return struct.pack("=IB3x8s", can_id, len(payload), payload)


def fd_frame(can_id, payload, brs):
    flags = CANFD_FDF | (CANFD_BRS if brs else 0)
    data = payload + bytes(64 - len(payload))
    return struct.pack("=I4B64s", can_id, len(payload), flags, 0, 0, data)


def sweep(iface, bitrate):
    if not can_iface_up(iface, bitrate):
        return "接口配置失败"
    time.sleep(0.2)
    sock = open_fd_sock(iface)
    seen = {}
    variants = [
        ("CL", lambda cid: classic_frame(cid, ENABLE_FRAME)),
        ("FD", lambda cid: fd_frame(cid, ENABLE_FRAME, brs=False)),
        ("FDB", lambda cid: fd_frame(cid, ENABLE_FRAME, brs=True)),
    ]
    next_round = 0
    next_send = time.monotonic() + 0.1
    end = time.monotonic() + 2.4
    while time.monotonic() < end:
        now = time.monotonic()
        if next_round < 8 and now >= next_send:
            can_id = next_round + 1
            for _, builder in variants:
                try:
                    sock.send(builder(can_id))
                except (TimeoutError, socket.timeout, OSError):
                    pass
            next_round += 1
            next_send = now + 0.15
        try:
            data = sock.recv(72)
            can_id = struct.unpack("=I", data[:4])[0] & 0x7FF
            length = data[4] & 0x0F
            payload = data[8:8 + length].hex().upper()
            seen.setdefault(can_id, []).append(payload)
        except socket.timeout:
            pass
    for can_id in range(1, 9):
        try:
            sock.send(classic_frame(can_id, DISABLE_FRAME))
            sock.send(fd_frame(can_id, DISABLE_FRAME, brs=True))
        except (TimeoutError, socket.timeout, OSError):
            pass
    parts = []
    for can_id in sorted(seen):
        if can_id <= 8:
            continue
        parts.append(f"{can_id:#04x}({len(seen[can_id])}帧,{seen[can_id][0][:12]})")
    return " ".join(parts) if parts else "无"


def main():
    iface = sys.argv[1] if len(sys.argv) > 1 else "can1"
    bitrates = DEFAULT_BITRATES
    if len(sys.argv) > 2:
        bitrates = [int(x) for x in sys.argv[2].split(",")]
    for bitrate in bitrates:
        result = sweep(iface, bitrate)
        print(f"{iface} 波特率 {bitrate}: {result}")


if __name__ == "__main__":
    main()
