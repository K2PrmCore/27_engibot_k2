#!/usr/bin/env python3
"""终端实时状态监视：Manager 授权/场景 + 控制命令 + 手柄输入 + 关节反馈。"""
import json
import os
import sys
import time

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from std_msgs.msg import String
    from sensor_msgs.msg import JointState
    from engibot_interfaces.msg import ControlCommand, InputState
except ImportError:
    print("缺少 ROS 环境：先 source /opt/ros/humble/setup.bash 和 install/setup.bash，"
          "或用 scripts/bringup/status_monitor.sh 启动。")
    raise SystemExit(2)

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

MODE = {0: "禁用", 1: "保持", 2: "速度", 3: "重力", 4: "遥操", 5: "关节跟随"}
FIRE = {0: "停火", 1: "预热", 2: "单发", 3: "连发"}
SCENE = {1: "底盘", 2: "Arm", 3: "龙门", 4: "发射"}
SA = {1: "给底盘", 2: "不给底盘", 3: "中位"}
SB = {1: "Hold", 2: "JointFollow", 3: "Gravity"}
DEST = {0: "空闲", 1: "底盘", 2: "龙门速度", 3: "底盘平移+发射瞄准", 4: "仅发射瞄准"}
BTN = [
    (1 << 0, "十字上"), (1 << 1, "十字下"), (1 << 2, "十字左"), (1 << 3, "十字右"),
    (1 << 4, "Start"), (1 << 5, "Back"), (1 << 6, "L3"), (1 << 7, "R3"),
    (1 << 8, "LB"), (1 << 9, "RB"), (1 << 12, "A"), (1 << 13, "B"),
    (1 << 14, "X"), (1 << 15, "Y"),
]

STALE = 0.5


def load_shooter_cfg():
    cfg = {
        "pitch_limits": [-0.35, 0.35],
        "yaw_limits": [-1.57, 1.57],
        "friction_target_speed": 480.0,
        "friction_ready_speed": 315.0,
    }
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    path = os.path.join(root, "install", "shooter_controller", "share",
                        "shooter_controller", "config", "shooter_controller.yaml")
    try:
        import yaml
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        params = data.get("shooter_controller", {}).get("ros__parameters", {})
        for key in cfg:
            if key in params:
                cfg[key] = params[key]
    except Exception:
        pass
    return cfg


def mode_name(table, value):
    return "{}({})".format(table.get(int(value), "?"), int(value))


def fmt_buttons(mask):
    names = [name for bit, name in BTN if mask & bit]
    return " ".join(names) if names else "无"


class Monitor(Node):
    def __init__(self):
        super().__init__("status_monitor")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.status = None
        self.status_t = 0.0
        self.cmd = None
        self.cmd_t = 0.0
        self.inp = None
        self.inp_t = 0.0
        self.jpos = {}
        self.jvel = {}
        self.joints_t = 0.0
        self.shooter_cfg = load_shooter_cfg()
        self.create_subscription(String, "/robot/manager_status", self.on_status, qos)
        self.create_subscription(ControlCommand, "/robot/control", self.on_cmd, qos)
        self.create_subscription(InputState, "/input/gamepad/raw", self.on_inp, qos)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)

    def on_status(self, msg):
        try:
            self.status = json.loads(msg.data)
        except Exception:
            self.status = None
        self.status_t = time.monotonic()

    def on_cmd(self, msg):
        self.cmd = msg
        self.cmd_t = time.monotonic()

    def on_inp(self, msg):
        self.inp = msg
        self.inp_t = time.monotonic()

    def on_joints(self, msg):
        for name, pos, vel in zip(msg.name, msg.position, msg.velocity):
            self.jpos[name] = pos
            self.jvel[name] = vel
        self.joints_t = time.monotonic()


def jp(mon, name, fmt="{:+.3f}"):
    if mon.jpos and (time.monotonic() - mon.joints_t) <= STALE and name in mon.jpos:
        return fmt.format(mon.jpos[name])
    return "  -  "


def jv(mon, name, fmt="{:+.2f}"):
    if mon.jvel and (time.monotonic() - mon.joints_t) <= STALE and name in mon.jvel:
        return fmt.format(mon.jvel[name])
    return " -  "


def scene_hint(st):
    scene = int(st.get("scene", 0))
    sa = int(st.get("sa", 0))
    shooter_grav = bool(st.get("shooter_gravity"))
    grav_tag = "  [发射头:对接重力柔顺保持中]" if shooter_grav else ""
    if scene == 1:
        return "左杆Y 前后 | 左杆X 左右平移 | 右杆X 原地旋转" + grav_tag
    if scene == 2:
        return "Arm 未上电；Y 切 Arm 模式，摇杆给不给底盘看 SA" + grav_tag
    if scene == 3:
        if sa == 1:
            return "摇杆当前还给底盘；按 X 切到 SA=2，再用右杆：Y=龙门vx  X=龙门vy" + grav_tag
        return "右杆Y=龙门vx | 右杆X=龙门vy（左杆空闲）；按 X 切回给底盘" + grav_tag
    if scene == 4:
        if shooter_grav:
            return "[对接重力柔顺中] pitch/yaw 顺从导向槽（可切十字右/左推龙门或底盘）；回本场景按 X 撤销"
        if sa == 1:
            s = "左杆=底盘平移 | 右杆Y=pitch 右杆X=yaw"
        else:
            s = "仅右杆瞄准（底盘不动）：Y=pitch X=yaw；按 X 切回带底盘平移"
        return s + " | Y 进对接重力 | LB 摩擦轮预热 | RB 单发 | RT 连发"
    return "-"


def build_lines(mon):
    now = time.monotonic()
    st = mon.status
    st_ok = st is not None and (now - mon.status_t) <= STALE
    lines = ["==== 遥控状态 {} ====".format(time.strftime("%H:%M:%S"))]

    if not st_ok:
        lines.append("状态: 无 /robot/manager_status（联合 launch 起来了吗？）")
    else:
        arm_txt = "已使能 ARMED" if st.get("armed") else "未使能 DISARMED"
        src = st.get("source") or ""
        if source_selected := (src != ""):
            on_txt = "在线" if st.get("online") else "离线"
            src_txt = src
        else:
            on_txt = "无活动输入"
            src_txt = "未选定(按A申请)"
        lines.append("来源 {:<16} {:<8} {:<16} 代次 {} 序号 {}".format(
            src_txt, on_txt, arm_txt,
            st.get("generation"), st.get("sequence")))
        scene = int(st.get("scene", 0))
        sa = int(st.get("sa", 0))
        sb = int(st.get("sb", 0))
        dest = int(st.get("destination", 0))
        gate = "回中门控!" if st.get("handover_blocked") else "正常"
        lines.append("场景 [{}]  SA {}  SB {}  摇杆去向 {}  门控 {}".format(
            SCENE.get(scene, "尚未选定"), SA.get(sa, "?"), SB.get(sb, "?"),
            DEST.get(dest, "?"), gate))

    lines.append("-- 输出命令 /robot/control --")
    c = mon.cmd
    if c is None or (now - mon.cmd_t) > STALE:
        lines.append("无 /robot/control 数据")
    else:
        lines.append("底盘 {:<10} vx={:+.2f} vy={:+.2f} wz={:+.2f}".format(
            mode_name(MODE, c.swerve_mode), c.chassis_twist.linear.x,
            c.chassis_twist.linear.y, c.chassis_twist.angular.z))
        lines.append("龙门 {:<10} vx={:+.2f} vy={:+.2f}".format(
            mode_name(MODE, c.gantry_mode), c.gantry_vx, c.gantry_vy))
        fric = ("开" if st.get("fric_armed") else "关") if st_ok else "-"
        lines.append("发射 {:<10} 火控 {:<9} pitch_rate={:+.2f} yaw_rate={:+.2f} 摩擦轮预热:{}".format(
            mode_name(MODE, c.shooter_mode), mode_name(FIRE, c.shooter_fire_mode),
            c.shooter_pitch_rate, c.shooter_yaw_rate, fric))
        lines.append("Arm {:<10} 云台 {:<10}".format(
            mode_name(MODE, c.arm_mode), mode_name(MODE, c.gimbal_mode)))

    lines.append("-- 输入 /input/gamepad/raw --")
    inp = mon.inp
    if inp is None or (now - mon.inp_t) > STALE:
        lines.append("无手柄数据（检查接收器 / js0 / gamepad_input）")
    else:
        lines.append("{}  左杆(x,y)=({:+.2f},{:+.2f})  右杆(x,y)=({:+.2f},{:+.2f})  扳机 L/R={}/{}".format(
            "在线" if inp.is_online else "离线",
            inp.left_stick_x / 32767.0, inp.left_stick_y / 32767.0,
            inp.right_stick_x / 32767.0, inp.right_stick_y / 32767.0,
            inp.left_trigger, inp.right_trigger))
        lines.append("按住键: {}".format(fmt_buttons(inp.buttons)))
    if st_ok:
        lines.append("当前键位: " + scene_hint(st))
        if not st.get("armed"):
            lines.append("未使能: 摇杆/扳机回中后按 A（按 A 时别按 X/Y/B/肩键/十字键/摇杆键）")

    lines.append("-- 关节反馈 --")
    cfg = mon.shooter_cfg
    pl, pu = cfg["pitch_limits"]
    yl, yu = cfg["yaw_limits"]
    lines.append("发射头 pitch {} / [{:+.2f},{:+.2f}]   yaw {} / [{:+.2f},{:+.2f}]".format(
        jp(mon, "shooter_pitch_joint"), pl, pu,
        jp(mon, "shooter_yaw_joint"), yl, yu))
    lines.append("摩擦轮 L {} R {} rad/s（目标 {:.0f} / 就绪 {:.0f}）".format(
        jv(mon, "shooter_fric_left_joint"), jv(mon, "shooter_fric_right_joint"),
        cfg["friction_target_speed"], cfg["friction_ready_speed"]))
    lines.append("拨弹盘 pos {} vel {}".format(
        jp(mon, "shooter_trigger_joint"), jv(mon, "shooter_trigger_joint")))
    lines.append("龙门 x={} y={}   底盘 轮速 FL/FR/RL/RR {} {} {} {}".format(
        jp(mon, "gantry_x_joint"), jp(mon, "gantry_y_joint"),
        jv(mon, "front_left_wheel2steer_joint"), jv(mon, "front_right_wheel2steer_joint"),
        jv(mon, "rear_left_wheel2steer_joint"), jv(mon, "rear_right_wheel2steer_joint")))
    return lines


def main():
    rclpy.init()
    mon = Monitor()
    out = sys.stdout
    out.write("\033[?25l")
    out.flush()
    last_draw = 0.0
    old_count = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(mon, timeout_sec=0.05)
            now = time.monotonic()
            if now - last_draw < 0.1:
                continue
            last_draw = now
            lines = build_lines(mon)
            buf = ["\033[H"]
            for i in range(max(len(lines), old_count)):
                text = lines[i] if i < len(lines) else ""
                buf.append(text + "\033[K\n")
            old_count = len(lines)
            out.write("".join(buf))
            out.flush()
    except KeyboardInterrupt:
        pass
    finally:
        out.write("\033[?25h\n")
        out.flush()
        try:
            mon.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
