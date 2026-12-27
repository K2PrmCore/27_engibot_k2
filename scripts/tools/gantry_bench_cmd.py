#!/usr/bin/env python3
"""台架测试（不用手柄/遥控器）：直接向 /robot/control 发 ControlCommand 驱动龙门。

原理：控制器只认 /robot/control 上的 ControlCommand（manager_session + 递增 sequence）。
本脚本用启动时刻的 monotonic 纳秒当 session（晚于 engibot_manager 启动 -> 更大），
new session 生效后 manager 的旧 session 帧会被控制器丢弃；脚本退出前发 DISABLED 帧。

用法（先 ./scripts/bringup/start_upper.sh 起 bringup，再另开终端）：
  source /opt/ros/humble/setup.bash && source install/setup.bash
  python3 scripts/tools/gantry_bench_cmd.py --hold --duration 3               # 保持当前位置 3s
  python3 scripts/tools/gantry_bench_cmd.py --vx 0.1 --duration 2             # x 轴 +0.1（rad/s? 按 k2 关节坐标/秒）
  python3 scripts/tools/gantry_bench_cmd.py --vy -0.1 --duration 2            # y 轴 -0.1
  python3 scripts/tools/gantry_bench_cmd.py --vx 0 --vy 0 --duration 1        # 速度模式零速（等效原地阻尼保持）

注意：
- 速度单位：ControlCommand.gantry_vx/gantry_vy 为物理速度（对应龙门轴坐标/秒），先给小值试。
- 软限位：gantry_controller.yaml 的 position_limits（x [-11.0, 0.1]、y [0.02, 7.8]）生效，
  位置在窗外时只放行朝窗内的速度。
- 脚本停止后控制器 0.2s 无命令超时自动回 Disabled（电机松力矩）；想再用手柄/ET08 需重启 bringup。
"""
import argparse
import time

import rclpy
from engibot_interfaces.msg import ControlCommand

MODE_DISABLED = 0
MODE_HOLD = 1
MODE_VELOCITY = 2


def make_msg(session, sequence, gantry_mode, vx, vy):
    msg = ControlCommand()
    msg.manager_session = session
    msg.sequence = sequence
    msg.authorization_generation = 1
    msg.source = "bench_cmd"
    # 其他机构一律 DISABLED，避免误动
    msg.swerve_mode = MODE_DISABLED
    msg.gimbal_mode = MODE_DISABLED
    msg.arm_mode = MODE_DISABLED
    msg.shooter_mode = MODE_DISABLED
    msg.shooter_fire_mode = 0
    msg.gantry_mode = gantry_mode
    msg.gantry_vx = vx
    msg.gantry_vy = vy
    return msg


def main():
    parser = argparse.ArgumentParser(description="龙门台架直发 /robot/control 测试脚本")
    parser.add_argument("--vx", type=float, default=0.0, help="gantry_vx (关节坐标/秒)")
    parser.add_argument("--vy", type=float, default=0.0, help="gantry_vy (关节坐标/秒)")
    parser.add_argument("--mode", choices=["velocity", "hold"], default="velocity",
                        help="velocity=速度模式(用 --vx/--vy)；hold=锁存当前位置保持")
    parser.add_argument("--duration", type=float, default=3.0, help="运行秒数")
    parser.add_argument("--rate", type=float, default=20.0, help="发布频率 Hz（>1/0.2s 命令超时）")
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("gantry_bench_cmd")
    pub = node.create_publisher(ControlCommand, "/robot/control", 1)

    session = time.monotonic_ns()
    sequence = 1
    mode = MODE_VELOCITY if args.mode == "velocity" else MODE_HOLD
    period = 1.0 / max(1.0, args.rate)

    if args.mode == "hold":
        print("hold 模式：锁存当前位置保持 %.1fs" % args.duration)
    else:
        print("velocity 模式：vx=%.3f vy=%.3f  %.1fs" % (args.vx, args.vy, args.duration))

    start = time.monotonic()
    try:
        while time.monotonic() - start < args.duration:
            msg = make_msg(session, sequence, mode, args.vx, args.vy)
            sequence += 1
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        # 退出前发几帧 DISABLED（让控制器立刻回 Disabled，不必等超时）
        for _ in range(10):
            pub.publish(make_msg(session, sequence, MODE_DISABLED, 0.0, 0.0))
            sequence += 1
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.shutdown()
        print("done (DISABLED sent)")


if __name__ == "__main__":
    main()
