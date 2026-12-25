#!/usr/bin/env python3
"""跨波特率使能探测（双通道同发版）：每个候选波特率下，can1/can2 同时向 8 个达妙
电机发使能帧（覆盖车接在任一通道的情况），两接口都监听应答；过滤自身发的帧
（ID 0x01..0x08），报告真实应答（通常在 master_id 0x11..0x18）。结束自动发失能帧。
用法：python3 scripts/can/bitrate_sweep.py [波特率列表，逗号分隔，默认 1M,500k,250k,125k,800k,400k]
"""
import socket
import struct
import subprocess
import sys
import time

ENABLE_FRAME = bytes.fromhex("FFFFFFFFFFFFFFFC")
DISABLE_FRAME = bytes.fromhex("FFFFFFFFFFFFFFFD")
DEFAULT_BITRATES = [1000000, 500000, 250000, 125000, 800000, 400000]


FD_MODE = True

def can_iface_up(iface, bitrate):
    subprocess.run(["sudo", "-n", "ip", "link", "set", iface, "down"], check=False)
    cmd = ["sudo", "-n", "ip", "link", "set", iface, "type", "can", "bitrate", str(bitrate)]
    if FD_MODE:
        cmd += ["dbitrate", "5000000", "fd", "on"]
    result = subprocess.run(cmd, capture_output=True)
    if result.returncode != 0:
        return False
    return subprocess.run(["sudo", "-n", "ip", "link", "set", iface, "up"]).returncode == 0


def open_can(iface):
    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((iface,))
    sock.settimeout(0.03)
    return sock


def sweep(bitrate):
    if not (can_iface_up("can1", bitrate) and can_iface_up("can2", bitrate)):
        return "配置失败"
    time.sleep(0.2)
    socks = [open_can("can1"), open_can("can2")]
    seen = {}
    sent = 0
    nxt = time.monotonic()
    end = time.monotonic() + 1.6
    while time.monotonic() < end:
        now = time.monotonic()
        if sent < 8 and now >= nxt:
            for sock in socks:
                sock.send(struct.pack("=IB3x8s", sent + 1, 8, ENABLE_FRAME))
            sent += 1
            nxt = now + 0.12
        for iface_index, sock in enumerate(socks):
            try:
                data = sock.recv(72)
                can_id = struct.unpack("=I", data[:4])[0] & 0x7FF
                dlc = data[4] & 0x0F
                seen.setdefault((iface_index, can_id), []).append(
                    data[8:8 + dlc].hex().upper())
            except socket.timeout:
                pass
    for slave in range(1, 9):
        for sock in socks:
            sock.send(struct.pack("=IB3x8s", slave, 8, DISABLE_FRAME))
    parts = []
    for (iface_index, can_id), frames in sorted(seen.items()):
        if can_id <= 8:
            continue  # 过滤自身发的使能帧（ID 恰为 0x01..0x08）
        parts.append(f"can{iface_index + 1}:{can_id:#04x}({len(frames)}帧,{frames[0][:12]})")
    return " ".join(parts) if parts else "无"


def main():
    global FD_MODE
    args = [a for a in sys.argv[1:]]
    if "--classic" in args:
        FD_MODE = False
        args.remove("--classic")
    bitrates = DEFAULT_BITRATES
    if args:
        bitrates = [int(x) for x in args[0].split(",")]
    for bitrate in bitrates:
        result = sweep(bitrate)
        print(f"波特率 {bitrate}: 应答 {result}")


if __name__ == "__main__":
    main()
