#!/usr/bin/env python3
"""龙门抖动探针：同时抓 can_dji 的 0x200/0x201（DJI esc1）和 /joint_states 的 gantry_x/y 统计。

用法（bringup 已起、龙门已使能/正在抖时，另开终端）：
  cd ~/spinalfrog/27_engibot_k2
  source /opt/ros/humble/setup.bash && source install/setup.bash
  python3 scripts/tools/gantry_probe.py            # 默认 2 秒
  python3 scripts/tools/gantry_probe.py --duration 3

输出各项的 n / min / max / span / mean 与粗略过零频率，用来判断：
  - 0x200 esc1 指令是否在动（控制器输出）还是恒 0（不是控制环）
  - 0x201 位置/转速反馈是否在抖
  - joint_states 里 x/y 位置速度的振幅
"""
import argparse
import select
import socket
import struct
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


def stats(name, arr, duration):
    if not arr:
        print("%-36s no data" % name)
        return
    lo, hi = min(arr), max(arr)
    mean = sum(arr) / len(arr)
    # 粗略过零频率（相对均值的符号翻转次数 / 2 / 时长）
    crossings = 0
    prev = None
    for v in arr:
        s = v > mean
        if prev is not None and s != prev:
            crossings += 1
        prev = s
    freq = crossings / 2.0 / max(duration, 1e-6)
    print("%-36s n=%-5d min=%-12.5g max=%-12.5g span=%-10.5g mean=%-10.5g ~freq=%.1fHz" % (
        name, len(arr), lo, hi, hi - lo, mean, freq))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--iface", default="can_dji")
    parser.add_argument("--duration", type=float, default=2.0)
    args = parser.parse_args()

    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((args.iface,))
    sock.setblocking(False)

    rclpy.init()
    node = Node("gantry_probe")
    rec = {"xs": [], "xv": [], "ys": [], "yv": [], "cmd": [], "ecd": [], "spd": [], "cur": []}

    def on_joint(msg):
        for i, name in enumerate(msg.name):
            if i >= len(msg.position):
                continue
            vel = msg.velocity[i] if i < len(msg.velocity) else 0.0
            if name == "gantry_x_joint":
                rec["xs"].append(msg.position[i])
                rec["xv"].append(vel)
            elif name == "gantry_y_joint":
                rec["ys"].append(msg.position[i])
                rec["yv"].append(vel)

    node.create_subscription(JointState, "/joint_states", on_joint, 200)

    t0 = time.time()
    end = t0 + args.duration
    while time.time() < end:
        r, _, _ = select.select([sock], [], [], 0.002)
        if r:
            try:
                d = sock.recv(16)
            except OSError:
                d = None
            if d:
                cid, ln = struct.unpack_from("=IB", d)
                if cid == 0x200 and ln == 8:
                    rec["cmd"].append(struct.unpack_from(">h", d, 8)[0])
                elif cid == 0x201 and ln == 8:
                    ecd = (d[8] << 8) | d[9]
                    spd = struct.unpack_from(">h", d, 10)[0]
                    cur = struct.unpack_from(">h", d, 12)[0]
                    rec["ecd"].append(ecd)
                    rec["spd"].append(spd)
                    rec["cur"].append(cur)
        rclpy.spin_once(node, timeout_sec=0.0)

    dur = time.time() - t0
    print("probe %.2fs iface=%s" % (dur, args.iface))
    stats("joint_states gantry_x pos", rec["xs"], dur)
    stats("joint_states gantry_x vel", rec["xv"], dur)
    stats("joint_states gantry_y pos", rec["ys"], dur)
    stats("joint_states gantry_y vel", rec["yv"], dur)
    stats("can 0x200 esc1 raw_current_cmd", rec["cmd"], dur)
    stats("can 0x201 ecd", rec["ecd"], dur)
    stats("can 0x201 speed_rpm", rec["spd"], dur)
    stats("can 0x201 current_raw", rec["cur"], dur)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
