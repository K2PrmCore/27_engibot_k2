#!/usr/bin/env python3
"""底盘 CAN 总线外部探测（不依赖 ROS，标准库 only）。

原理：底盘 8 个达妙电机（4 驱动 DMS3519 + 4 舵向 DM-J3507-2EC）控制帧发往
slave_id（0x01..0x08），应答帧来自 master_id（= slave_id + 0x10）。
本工具依次向 8 个 slave_id 发送"失能帧"（FF..FD，无副作用——电机本应处于
失能态），监听总线上所有报文，按 master_id 对号入座并报告未知节点。

用法：
  python3 scripts/can/probe_chassis_can.py can1                # 失能帧探测（默认，无副作用）
  python3 scripts/can/probe_chassis_can.py can1 2.5 enable     # 使能帧探测（电机零力矩使能，结束自动失能）
"""

import socket
import struct
import sys
import time

ENABLE_FRAME = bytes.fromhex("FFFFFFFFFFFFFFFC")
DISABLE_FRAME = bytes.fromhex("FFFFFFFFFFFFFFFD")
CAN_SFF_MASK = 0x7FF

# slave_id -> (master_id, 关节描述)
MOTORS = {
    0x01: (0x11, "front_left  驱动 DMS3519"),
    0x02: (0x12, "rear_left   驱动 DMS3519"),
    0x03: (0x13, "rear_right  驱动 DMS3519"),
    0x04: (0x14, "front_right 驱动 DMS3519"),
    0x05: (0x15, "front_left  舵向 DM-J3507-2EC"),
    0x06: (0x16, "rear_left   舵向 DM-J3507-2EC"),
    0x07: (0x17, "rear_right  舵向 DM-J3507-2EC"),
    0x08: (0x18, "front_right 舵向 DM-J3507-2EC"),
}


def main():
    iface = sys.argv[1] if len(sys.argv) > 1 else "can1"
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else 2.5
    mode = sys.argv[3].lower() if len(sys.argv) > 3 else "disable"
    if mode not in ("disable", "enable"):
        print("mode 只能是 disable（默认，无副作用）或 enable（零力矩使能探测，结束自动失能）")
        return 1
    probe_frame = ENABLE_FRAME if mode == "enable" else DISABLE_FRAME
    sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((iface,))
    sock.settimeout(0.05)

    received = {}
    sent = 0
    t_end = time.monotonic() + duration
    next_send = time.monotonic() + 0.1
    send_interval = duration / 9.0

    print(f"在 {iface} 上探测 {duration:.1f}s：依次{mode} 8 个电机并监听应答…")
    while time.monotonic() < t_end:
        now = time.monotonic()
        if sent < len(MOTORS) and now >= next_send:
            slave = list(MOTORS)[sent]
            frame = struct.pack("=IB3x8s", slave, len(probe_frame), probe_frame)
            try:
                sock.send(frame)
            except OSError as error:
                print(f"  发送 slave {slave:#04x} 失败：{error}")
            sent += 1
            next_send = now + send_interval
        try:
            data = sock.recv(16)
            can_id, dlc = struct.unpack("=IB", data[:5])
            can_id &= CAN_SFF_MASK
            payload = data[8:8 + dlc]
            received.setdefault(can_id, []).append(payload.hex().upper())
        except socket.timeout:
            continue

    if mode == "enable":
        # 探测结束：逐个发失能帧恢复，避免电机停留在使能态
        cleanup = 0
        for slave in MOTORS:
            frame = struct.pack("=IB3x8s", slave, len(DISABLE_FRAME), DISABLE_FRAME)
            try:
                sock.send(frame)
                cleanup += 1
            except OSError:
                pass
        print(f"探测结束，已发送 {cleanup} 个失能帧恢复电机到失能态。")
    sock.close()

    master_to_slave = {master: slave for slave, (master, _) in MOTORS.items()}
    print(f"\n共发送 {sent} 个失能帧，收到 {sum(len(v) for v in received.values())} 帧：")
    if not received:
        print("  总线上没有任何应答。")
        print("  排查建议：底盘未上电 / 接的不是这个通道（换 can2 再试）/")
        print("           CAN_H、CAN_L 接反 / 终端电阻缺失 / 电机 ID 与 URDF 配置不符")
        return
    for slave, (master, desc) in MOTORS.items():
        if master in received:
            print(f"  ✓ 电机 {slave:#04x}（应答 {master:#04x}）{desc}：{len(received[master])} 帧")
    unknown = {k: v for k, v in received.items() if k not in master_to_slave.values()}
    for can_id, payloads in sorted(unknown.items()):
        print(f"  ? 未知节点 {can_id:#06x}：{len(payloads)} 帧，首帧数据 {payloads[0]}")


if __name__ == "__main__":
    main()
