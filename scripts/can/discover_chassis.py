#!/usr/bin/env python3
"""终极底盘发现（单通道独立版）：每个波特率下对每个通道独立做——
  1) 探活：发 3 帧 FD 使能帧，若发送超时（队列被无 ACK 重传塞满）则该通道线上
     无活节点，跳过；
  2) 存活通道上向全 ID 段（0x01..max_id）以经典+FD 双格式发使能帧并监听应答；
  3) 过滤自身发送的 ID，报告真实应答（master_id 0x11..0x18 或其他未知节点）。
结束自动发失能帧恢复。
用法：python3 scripts/can/discover_chassis.py [max_id_hex] [波特率列表逗号分隔]
  默认 max_id=0x7F，波特率 1M,500k,250k,800k,400k
"""
import socket
import struct
import subprocess
import sys
import time

ENABLE_FRAME = bytes.fromhex("FFFFFFFFFFFFFFFC")
DISABLE_FRAME = bytes.fromhex("FFFFFFFFFFFFFFFD")
CANFD_FDF = 0x04
SOL_CAN_RAW = 1
CAN_RAW_FD_FRAMES = 5
DEFAULT_BITRATES = [1000000, 500000, 250000, 800000, 400000]


def can_iface_up(iface, bitrate):
    subprocess.run(["sudo", "-n", "ip", "link", "set", iface, "down"], check=False)
    cmd = ["sudo", "-n", "ip", "link", "set", iface, "type", "can",
           "bitrate", str(bitrate), "dbitrate", "5000000", "fd", "on"]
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


def fd_frame(can_id, payload):
    data = payload + bytes(64 - len(payload))
    return struct.pack("=I4B64s", can_id, len(payload), CANFD_FDF, 0, 0, data)


def channel_alive(sock, retries=3):
    """发探活帧：发送不超时 = 线上有节点 ACK（帧能完成），返回 True。"""
    for _ in range(retries):
        try:
            sock.send(fd_frame(0x7E0, ENABLE_FRAME))
        except (TimeoutError, socket.timeout, OSError):
            return False
    return True


def drain_rx(sock, seconds, seen, iface_index):
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        try:
            data = sock.recv(72)
            can_id = struct.unpack("=I", data[:4])[0] & 0x7FF
            length = data[4] & 0x0F
            payload = data[8:8 + length].hex().upper()
            seen.setdefault((iface_index, can_id), []).append(payload)
        except socket.timeout:
            pass


def scan_channel(iface_index, sock, ids, disable_frames=True):
    seen = {}
    next_idx = 0
    next_send = time.monotonic() + 0.1
    end = time.monotonic() + max(2.0, len(ids) * 0.03 + 1.0)
    while time.monotonic() < end:
        now = time.monotonic()
        if next_idx < len(ids) and now >= next_send:
            can_id = ids[next_idx]
            try:
                sock.send(classic_frame(can_id, ENABLE_FRAME))
                sock.send(fd_frame(can_id, ENABLE_FRAME))
            except (TimeoutError, socket.timeout, OSError):
                return seen, False  # 总线死了（队列塞满），提前结束
            next_idx += 1
            next_send = now + 0.02
        drain_rx(sock, 0.0, seen, iface_index)
    if disable_frames:
        for can_id in ids:
            try:
                sock.send(classic_frame(can_id, DISABLE_FRAME))
            except (TimeoutError, socket.timeout, OSError):
                break
    drain_rx(sock, 0.3, seen, iface_index)
    return seen, True


def sweep(max_id, bitrate):
    if not (can_iface_up("can1", bitrate) and can_iface_up("can2", bitrate)):
        return "接口配置失败"
    time.sleep(0.2)
    socks = [open_fd_sock("can1"), open_fd_sock("can2")]
    alive = []
    for index, sock in enumerate(socks):
        if channel_alive(sock):
            alive.append((index, sock))
        else:
            try:
                sock.close()
            except OSError:
                pass
    if not alive:
        return "两个通道线上都无 ACK（车没上电 / 接线不通）"
    ids = list(range(1, max_id + 1))
    parts = []
    for index, sock in alive:
        seen, _ = scan_channel(index, sock, ids)
        for (i, can_id), frames in sorted(seen.items()):
            if can_id <= max_id:
                continue
            parts.append(f"can{i + 1}:{can_id:#06x}({len(frames)}帧,{frames[0][:12]})")
        note = "can1" if index == 0 else "can2"
        if not any(key[0] == index and key[1] > max_id for key in seen):
            parts.append(f"[{note} 探活通过但无应答]")
    summary = f"存活通道 {len(alive)} 个；" + (" ".join(parts) if parts else "无任何应答帧")
    return summary


def main():
    args = sys.argv[1:]
    max_id = int(args[0], 0) if args else 0x7F
    bitrates = DEFAULT_BITRATES
    if len(args) > 1:
        bitrates = [int(x) for x in args[1].split(",")]
    for bitrate in bitrates:
        print(f"波特率 {bitrate}: {sweep(max_id, bitrate)}")


if __name__ == "__main__":
    main()
