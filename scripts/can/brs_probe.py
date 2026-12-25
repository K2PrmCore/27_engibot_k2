#!/usr/bin/env python3
"""FD+BRS 使能帧探测：向 0x01..0x08 发带 BRS 的 FD 使能帧（数据段 5M 生效），
同时保留无 BRS 版本对照；can1 发，can1/can2 都监听（过滤自发 ID 0x01..0x08）。
结束发失能帧（FD+BRS）恢复。
用法：python3 scripts/can/brs_probe.py [can1]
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


def bring_up(iface, bitrate=1000000, dbitrate=5000000):
    subprocess.run(["sudo", "-n", "ip", "link", "set", iface, "down"], check=False)
    subprocess.run(["sudo", "-n", "ip", "link", "set", iface, "type", "can",
                    "bitrate", str(bitrate), "sample-point", "0.75",
                    "dbitrate", str(dbitrate), "dsample-point", "0.75", "fd", "on"],
                   check=True)
    subprocess.run(["sudo", "-n", "ip", "link", "set", iface, "up"], check=True)


def open_fd_sock(iface):
    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
    sock.bind((iface,))
    sock.settimeout(0.02)
    return sock


def fd_frame(can_id, payload, brs):
    flags = CANFD_FDF | (CANFD_BRS if brs else 0)
    data = payload + bytes(64 - len(payload))
    return struct.pack("=I4B64s", can_id, len(payload), flags, 0, 0, data)


def main():
    iface = sys.argv[1] if len(sys.argv) > 1 else "can1"
    bring_up(iface)
    sender = open_fd_sock(iface)
    listener = open_fd_sock(iface)
    other = open_fd_sock("can2") if iface == "can1" else None

    seen = {}
    end = time.monotonic() + 3.0
    next_id = 1
    next_send = time.monotonic() + 0.1
    print(f"在 {iface} 上以 FD+BRS(数据段5M) 发使能帧，监听本接口+对端…")
    while time.monotonic() < end:
        now = time.monotonic()
        if next_id <= 8 and now >= next_send:
            try:
                sender.send(fd_frame(next_id, ENABLE_FRAME, brs=True))
                sender.send(fd_frame(next_id, ENABLE_FRAME, brs=False))
            except (TimeoutError, socket.timeout):
                pass
            next_id += 1
            next_send = now + 0.15
        for tag, sock in ((iface, listener), ("can2", other)):
            if sock is None:
                continue
            try:
                data = sock.recv(72)
                can_id = struct.unpack("=I", data[:4])[0] & 0x7FF
                flags = data[5]
                dlc = data[4] & 0x0F
                payload = data[8:8 + dlc].hex().upper()
                fd_bit = "FD" if flags & CANFD_FDF else "CL"
                brs_bit = "+BRS" if flags & CANFD_BRS else ""
                seen.setdefault((tag, can_id, fd_bit + brs_bit), []).append(payload)
            except socket.timeout:
                pass
    # 恢复失能
    for can_id in range(1, 9):
        try:
            sender.send(fd_frame(can_id, DISABLE_FRAME, brs=True))
        except (TimeoutError, socket.timeout):
            pass
    print("已发送 FD+BRS 失能帧恢复。")

    interesting = {key: frames for key, frames in seen.items() if key[1] > 8}
    if not interesting:
        print("无任何真实应答（0x01-0x08 的自发帧已过滤）。")
        return
    print("收到应答：")
    for (tag, can_id, fmt), frames in sorted(interesting.items()):
        print(f"  {tag} {can_id:#04x} [{fmt}] {len(frames)} 帧，首帧 {frames[0]}")


if __name__ == "__main__":
    main()
