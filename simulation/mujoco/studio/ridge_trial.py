"""Headless Studio keyboard peer for the RMUC 2027 lateral crossing trial."""

import json
import math
import os
import signal
import sys

from analyze import chassis, crossed, layout
from keyboard import MAX_AGE, PREFIX


def run(stream, output, flat=False):
    _, q, v, _ = layout(stream.readline().strip())
    first = previous = enable = start = None
    y_start = y_end = yaw_start = None
    peak_wz = peak_yaw = 0.0
    for line in stream:
        snapshot = json.loads(line)
        state = snapshot["state"]
        reason, armed = snapshot["keyboard"]
        t, y = state[0], state[q + 1]
        if first is None:
            first = t
        if previous is not None and (t < previous or (enable is not None and t - previous > MAX_AGE)):
            raise RuntimeError("仿真时间回退或快照中断")
        previous = t
        key = ""
        if enable is None:
            if armed:
                raise RuntimeError("试车前 Manager 已使能")
            if t - first >= 4.0 and armed is False and not reason:
                enable = t
        if enable is not None and start is None:
            if armed:
                start = t
            elif t - enable >= 2.0:
                raise RuntimeError("Manager 未确认键盘使能")
            elif t - enable < 0.15:
                key = "E"
        if start is not None:
            elapsed = t - start
            if elapsed < 6.4 and (not armed or reason):
                raise RuntimeError("横移期间键盘离线或 Manager 失能")
            # With all four modules pointing forward a pure lateral start can
            # oscillate near zero steer. Approach the test line diagonally.
            if 0.4 <= elapsed < 0.95:
                key = "S A"
            elif 0.95 <= elapsed < 1.9:
                key = "A"
            elif 2.5 <= elapsed < 5.6:
                key = "D"
                yaw, _, _, wz = chassis(state, q, v)
                if y_start is None:
                    y_start, yaw_start = y, yaw
                y_end = y
                peak_wz = max(peak_wz, abs(wz))
                peak_yaw = max(peak_yaw, abs(math.remainder(yaw - yaw_start, math.tau)))
            elif elapsed >= 6.4:
                key = "X"
                if elapsed >= 6.6 and armed is False:
                    trial = "平地对照" if flat else "跨坡"
                    if not crossed(y_start, y_end, flat):
                        raise RuntimeError(f"未完成{trial}，D 段 y 从 {y_start:.3f} 到 {y_end:.3f} m")
                    return (f"右移{trial}完成，D 段 y 从 {y_start:.3f} 到 {y_end:.3f} m，"
                            f"偏航角速度峰值 {peak_wz:.3f} rad/s，"
                            f"最大航向偏差 {math.degrees(peak_yaw):.2f}°")
                if elapsed >= 8.4:
                    raise RuntimeError("Manager 未确认失能")
        output.write(PREFIX + f"{t} {key}\n".encode("ascii"))
        output.flush()
    raise RuntimeError("试车结束前快照流已关闭")


def timeout(*_):
    raise RuntimeError("等待仿真快照或 Manager 超时")


if __name__ == "__main__":
    if os.getenv("ROS_LOCALHOST_ONLY") != "1" or os.getenv("ROS_DOMAIN_ID") != "92":
        sys.exit("仅允许在本机仿真域 92 运行跨坡试车")
    signal.signal(signal.SIGALRM, timeout)
    signal.alarm(45)
    try:
        print(run(sys.stdin, sys.stdout.buffer, "--flat" in sys.argv), file=sys.stderr)
    except (RuntimeError, ValueError) as error:
        sys.exit(f"跨坡试车终止，{error}")
