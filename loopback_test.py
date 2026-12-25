#!/usr/bin/env python3
"""适配器双通道自环测试：can1 发 -> can2 听，再反向。需要两通道已拉起并短接。"""
import socket
import struct
import time


def open_can(iface):
    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((iface,))
    sock.settimeout(0.05)
    return sock


def listen(sock, seconds):
    seen = []
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        try:
            data = sock.recv(16)
            can_id = struct.unpack("=I", data[:4])[0] & 0x7FF
            seen.append(hex(can_id))
        except socket.timeout:
            pass
    return seen


def main():
    s1, s2 = open_can("can1"), open_can("can2")
    frame = struct.pack("=IB3x8s", 0x456, 4, b"\x11\x22\x33\x44")

    s1.send(frame)
    seen2 = listen(s2, 0.8)
    text = ", ".join(seen2) if seen2 else "无"
    print(f"can1 发帧 0x456 -> can2 收到: {text}")

    s2.send(frame)
    seen1 = listen(s1, 0.8)
    text = ", ".join(seen1) if seen1 else "无"
    print(f"can2 发帧 0x456 -> can1 收到: {text}")


if __name__ == "__main__":
    main()
