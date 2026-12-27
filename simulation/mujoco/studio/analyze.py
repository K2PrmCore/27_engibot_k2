"""Read a K2 drive recording without ROS or MuJoCo. Times are in seconds."""

import argparse
from contextlib import ExitStack, closing
import csv
import json
import math
from pathlib import Path
import sqlite3
import struct


MAX_GAP = 0.1  # Same discontinuity cutoff as windows_viewer.Stream.
COMMAND_TIMEOUT = 0.2  # engibot_interfaces/timeouts.hpp
SUSPENSION_SUFFIX = "_suspension_joint"
WHEELS = ("front_left", "rear_left", "rear_right", "front_right")


def physics_columns(fields):
    columns = fields[1:]
    if "collision_geom_a" in fields:
        columns.extend(("collision_name_a", "collision_name_b"))
    return columns


def layout(label):
    fields, *joints = label.split("|")
    if fields != "time,qpos,qvel":
        raise ValueError("无法识别快照布局")
    axes = {}
    base = None
    for entry in joints:
        name, kind, q, v = entry.split(":")
        if name == "chassis_free_joint" and kind == "0":
            base = int(q), int(v)
        elif kind == ("2" if name.endswith(SUSPENSION_SUFFIX) else "3"):
            axes[name] = int(q), int(v)
        else:
            raise ValueError(f"不支持的关节 {name}")
    if base is None:
        raise ValueError("录制中缺少底盘自由关节")
    nq, nv = 7 + len(axes), 6 + len(axes)
    q0, v0 = base
    if (sorted([*range(q0, q0 + 7), *(q for q, _ in axes.values())]) != list(range(nq))
            or sorted([*range(v0, v0 + 6), *(v for _, v in axes.values())]) != list(range(nv))):
        raise ValueError("快照关节索引不连续或重复")
    indices = {name: (q + 1, v + nq + 1) for name, (q, v) in axes.items()}
    return struct.Struct(f"<{1 + nq + nv}d"), q0 + 1, v0 + nq + 1, indices


def suspension_axes(axes):
    return {name.removesuffix(SUSPENSION_SUFFIX): q for name, (q, _) in axes.items()
            if name.endswith(SUSPENSION_SUFFIX)}


def update_travel(travel, slides, state):
    for wheel, i in slides.items():
        lo, hi = travel.get(wheel, (state[i], state[i]))
        travel[wheel] = min(lo, state[i]), max(hi, state[i])


def travel_text(ranges):
    # Slide displacement is measured along the wheel's path, not at the gas spring.
    return "悬挂沿轴位移（mm，正值为压缩）" + "，".join(
        f"{wheel} [{lo*1000:.2f}, {hi*1000:.2f}]" for wheel, (lo, hi) in ranges.items())


def chassis(state, q, v):
    # MuJoCo free-joint translation is world-relative, angular velocity body-relative.
    w, a, b, c = state[q+3:q+7]
    ux, uy, uz = state[v:v+3]
    vx = (1-2*(b*b+c*c))*ux + 2*(a*b+w*c)*uy + 2*(a*c-w*b)*uz
    vy = 2*(a*b-w*c)*ux + (1-2*(a*a+c*c))*uy + 2*(b*c+w*a)*uz
    yaw = math.atan2(2*(a*b+w*c), 1-2*(b*b+c*c))
    return yaw, vx, vy, state[v+5]


class Latest:
    """Linear merge in receipt order. Never match a command from a future frame."""

    def __init__(self, db, table):
        self.rows = iter(db.execute(f"SELECT * FROM {table} ORDER BY id"))
        self.next = next(self.rows, None)
        self.row = None

    def at(self, wall):
        while self.next is not None and self.next["wall"] <= wall:
            self.row = self.next
            self.next = next(self.rows, None)
        return self.row


def physics_samples(db, fields, stats, geoms=()):
    unpack = struct.Struct(f"<{len(fields)}d").unpack
    slip = [name for name in fields if name.endswith("_slip_mps")]
    for t, blob in db.execute("SELECT t,state FROM physics ORDER BY id"):
        sample = dict(zip(fields, unpack(blob)))
        stats["physics_frames"] += 1
        stats["collision_steps"] += int(sample.get("collision_steps", 0))
        if "ccd_tolerance" in sample:
            stats["ccd_tolerance"] = sample["ccd_tolerance"]
        if "downward_wheel_contacts" in sample:
            stats["downward_wheel_contacts"] = (stats.get("downward_wheel_contacts", 0)
                                                 + int(sample["downward_wheel_contacts"]))
        if "collision_geom_a" in sample and sample["collision_peak_n"] > 0:
            for side in ("a", "b"):
                geom = int(sample["collision_geom_" + side])
                sample["collision_name_" + side] = geoms[geom] if 0 <= geom < len(geoms) else f"geom#{geom}"
            if sample["collision_peak_n"] > stats.get("collision_peak_n", 0):
                stats["peak_contact"] = {
                    "time": sample["collision_peak_time"],
                    "a": sample["collision_name_a"], "b": sample["collision_name_b"],
                    "normal": [sample["collision_normal_" + axis] for axis in "xyz"],
                }
        for key in ("collision_peak_n", "period_max_ms"):
            if sample.get(key, 0) > stats.get(key, -1):
                stats[key] = sample.get(key, 0)
                stats[key + "_t"] = t
        for name in slip:
            if sample[name] > stats.get("peak_slip_mps", -1):
                stats.update(peak_slip_mps=sample[name], peak_slip_t=t,
                             peak_slip_wheel=name.removesuffix("_slip_mps"))
        yield t, sample


def crossed(y_start, y_end, flat):
    # Flat spawn faces +X and the red spawn faces -X.
    direction = -1 if flat else 1
    return y_start * direction < -0.4 and y_end * direction > 0.4


def lateral_summary(states, q, v, axes, begin):
    # Compare the same part of each D segment, excluding acceleration and release.
    samples = [s for s in states if begin + 1.0 <= s[0] < begin + 2.8]
    if not samples:
        return ""
    velocities = [chassis(s, q, v) for s in samples]
    vx = sum(row[1] for row in velocities) / len(samples)
    vy = sum(row[2] for row in velocities) / len(samples)
    line = f"\nD 后 1.0–2.8 s 均值（{len(samples)} 帧，正偏向车头），车体系 vx {vx:+.4f} m/s"
    if math.hypot(vx, vy) > 1e-6:
        line += f"，相对正右方向偏差 {math.degrees(math.atan2(vx, -vy)):+.2f}°"
    errors = []
    for wheel in WHEELS:
        axis = axes.get(wheel + "_steer2dummy_joint")
        if axis:
            # Reversing wheel speed makes steering angles separated by pi equivalent.
            error = sum(math.remainder(s[axis[0]] + math.pi / 2, math.pi) for s in samples)
            errors.append(f"{wheel} {math.degrees(error / len(samples)):+.2f}°")
    if errors:
        line += "，实际舵角相对 −90° 偏差（模 π）" + "，".join(errors)
    return line


def ridge_summary(db, unpacker, q, v, axes, fields, flat):
    # Exclude the diagonal approach and any arm contacts after X.
    keys = list(db.execute("SELECT t,keys FROM keyboard ORDER BY id"))
    segment = next(((t, end) for (t, key), (end, _) in zip(keys, keys[1:]) if key == "D"), None)
    if not segment:
        return "没有完整的 D 段"
    begin, end = segment
    frames = db.execute("SELECT state FROM frames WHERE t>=? AND t<? ORDER BY id", segment)
    states = [unpacker.unpack(blob) for blob, in frames]
    if not states:
        return "D 段缺少快照"
    y0, y1 = states[0][q+1], states[-1][q+1]
    yaw0 = chassis(states[0], q, v)[0]
    angle = max(abs(math.remainder(chassis(s, q, v)[0] - yaw0, math.tau)) for s in states)
    wz = max(abs(s[v+5]) for s in states)
    result = ("已完成" if crossed(y0, y1, flat) else "未完成") + ("平地对照" if flat else "跨坡")
    line = (f"D 段 {begin:.3f}–{end:.3f} s，{result}，y 从 {y0:.3f} 到 {y1:.3f} m，"
            f"偏航角速度峰值 {wz:.3f} rad/s，最大航向偏差 {math.degrees(angle):.2f}°")
    slides = suspension_axes(axes)
    if slides:
        travel = {}
        for state in states:
            update_travel(travel, slides, state)
        line += "，" + travel_text(travel)
    if fields:
        unpack = struct.Struct(f"<{len(fields)}d").unpack
        samples = [unpack(b) for b, in db.execute("SELECT state FROM physics WHERE t>? AND t<=?", segment)]
        if samples:
            for key, label in (("collision_steps", "非支撑接触步数"), ("downward_wheel_contacts", "轮胎向下接触点数")):
                if key in fields:
                    index = fields.index(key)
                    line += f"，{label} {sum(int(row[index]) for row in samples)}"
    return line + lateral_summary(states, q, v, axes, begin)


def summarize(path, csv_path=None, ridge=False):
    """One streaming pass over a consistent, read-only SQLite snapshot."""
    with ExitStack() as stack:
        uri = Path(path).resolve().as_uri() + "?mode=ro"
        db = stack.enter_context(closing(sqlite3.connect(uri, uri=True)))
        db.row_factory = sqlite3.Row
        db.execute("BEGIN")
        meta = {k: json.loads(v) for k, v in db.execute("SELECT key,value FROM metadata")}
        if meta.get("version") != 1 or not meta.get("layout"):
            raise ValueError("录制版本不兼容或没有快照布局")
        unpacker, q, v, axes = layout(meta["layout"])
        fields = meta["physics_layout"].split(",") if meta.get("physics_layout") else []
        if fields and fields[0] != "time":
            raise ValueError("无法识别物理遥测布局")
        writer = None
        if csv_path:
            out = stack.enter_context(Path(csv_path).open("x", encoding="utf-8", newline=""))
            writer = csv.writer(out)
            axis_names = [name + suffix for name in axes for suffix in
                          (("_m", "_m_s") if name.endswith(SUSPENSION_SUFFIX) else ("_rad", "_rad_s"))]
            writer.writerow(["t", "wall", "x", "y", "z", "qw", "qx", "qy", "qz", "yaw_rad", "vx", "vy", "wz",
                             "speed_mps", "accel_mps2", "target_vx", "target_vy", "target_wz",
                             "command_age_s", "source", "mode", "arm_mode", "gimbal_mode",
                             "keys", "reason", "armed", "scene", "sb", "sequence", "gimbal_yaw_rate",
                             "arm_vx", "arm_vy", "arm_vz", "arm_wx", "arm_wy", "arm_wz",
                             *axis_names, *physics_columns(fields)])
        stats = measure(db, meta, unpacker, q, v, axes, fields, writer)
        if ridge:
            stats["ridge"] = ridge_summary(db, unpacker, q, v, axes, fields, meta.get("world") == "flat")
        return stats


def measure(db, meta, unpacker, q, v, axes, fields, writer):
    stats = dict(frames=0, distance_m=0., peak_speed_mps=0., peak_accel_mps2=0.,
                 peak_wz_rad_s=0., max_gap_s=0., gaps=0, breaks=0, dropped=meta.get("dropped"),
                 tracking_frames=0, physics_frames=0, collision_steps=0)
    for key in ("control_rate_hz", "mhe", "mhe_correction", "steer_load_nm"):
        if key in meta:
            stats[key] = meta[key]
    # Snapshots are sent after a complete control cycle, every ~16 ms at 125 Hz.
    stats["gap_threshold_ms"] = 24 if stats.get("control_rate_hz") == 125 else 15
    physics = physics_samples(db, fields, stats, meta.get("geom_names", ())) if fields else iter(())
    columns = physics_columns(fields)
    sample = next(physics, None)
    keys, manager, commands = (Latest(db, table) for table in ("keyboard", "manager", "commands"))
    last = last_manager = None
    status = {}
    linear_sq = angular_sq = 0.
    slides = suspension_axes(axes)
    travel = {}
    for t, wall, blob in db.execute("SELECT t,wall,state FROM frames ORDER BY id"):
        state = unpacker.unpack(blob)
        if (not all(map(math.isfinite, state)) or abs(state[0] - t) > 1e-6
                or abs(math.hypot(*state[q+3:q+7]) - 1) > 1e-4):
            raise ValueError(f"第 {stats['frames'] + 1} 帧状态、仿真时间或底盘四元数无效")
        x, y, z = state[q:q+3]
        ux, uy = state[v:v+2]
        yaw, vx, vy, wz = chassis(state, q, v)
        speed = math.hypot(ux, uy)
        stats["frames"] += 1
        stats["peak_speed_mps"] = max(stats["peak_speed_mps"], speed)
        stats["peak_wz_rad_s"] = max(stats["peak_wz_rad_s"], abs(wz))
        if slides:
            update_travel(travel, slides, state)
        accel = None
        if last is None:
            t0, wall0 = t, wall
            stats["start_xy"] = [x, y]
        else:
            dt = t - last[0]
            stats["max_gap_s"] = max(stats["max_gap_s"], dt)
            stats["gaps"] += dt > stats["gap_threshold_ms"] / 1000 + 1e-9
            if 0 < dt <= MAX_GAP:
                stats["distance_m"] += math.hypot(x - last[1], y - last[2])
                accel = math.hypot(ux - last[3], uy - last[4]) / dt
                stats["peak_accel_mps2"] = max(stats["peak_accel_mps2"], accel)
            else:
                stats["breaks"] += 1
        last = t, x, y, ux, uy
        event = manager.at(wall)
        if event is not last_manager:
            last_manager = event
            status = json.loads(event["status"])
        cmd = commands.at(wall)
        age = wall - cmd["wall"] if cmd else None
        target = (None, None, None)
        if cmd and age <= COMMAND_TIMEOUT and cmd["mode"] == 2 and status.get("armed", True):
            target = cmd["vx"], cmd["vy"], cmd["wz"]
            linear_sq += (vx - target[0])**2 + (vy - target[1])**2
            angular_sq += (wz - target[2])**2
            stats["tracking_frames"] += 1
        while sample and sample[0] < t:
            sample = next(physics, None)
        if writer:
            data = sample[1] if sample and sample[0] == t else {}
            key = keys.at(wall)
            writer.writerow([t, wall, x, y, z, *state[q+3:q+7], yaw, vx, vy, wz, speed, accel, *target, age,
                             *(cmd[k] if cmd else None for k in ("source", "mode", "arm_mode", "gimbal_mode")),
                             key["keys"] if key else None, key["reason"] if key else None,
                             status.get("armed"), status.get("scene"), status.get("sb"),
                             *(cmd[k] if cmd and age <= COMMAND_TIMEOUT else None for k in
                               ("sequence", "gimbal_yaw_rate", "arm_vx", "arm_vy", "arm_vz",
                                "arm_wx", "arm_wy", "arm_wz")),
                             *(state[i] for pair in axes.values() for i in pair),
                             *(data.get(name) for name in columns)])
    if last is None:
        raise ValueError("本次录制没有快照")
    if travel:
        stats["suspension_m"] = travel
    # Include physics-only intervals even if the corresponding viewer frame was lost.
    for _ in physics:
        pass
    stats.update(end_xy=[x, y], sim_s=t - t0, wall_s=wall - wall0,
                 realtime_factor=(t - t0) / (wall - wall0) if wall > wall0 else None)
    n = stats["tracking_frames"]
    if n:
        stats.update(velocity_rmse_mps=math.sqrt(linear_sq / n), wz_rmse_rad_s=math.sqrt(angular_sq / n))
    stats["transitions"] = []
    previous = None
    armed_since = None
    armed_s = 0.
    for stamp, raw in db.execute("SELECT wall,status FROM manager ORDER BY id"):
        msg = json.loads(raw)
        current = [msg.get(k) for k in ("armed", "scene", "sb", "source")]
        if current[0] and armed_since is None:
            armed_since = stamp
        if not current[0] and armed_since is not None:
            armed_s += stamp - armed_since
            armed_since = None
        if current != previous:
            stats["transitions"].append(dict(wall=stamp, armed=current[0], scene=current[1],
                                             sb=current[2], source=current[3]))
            previous = current
    if previous:
        stats["armed_s"] = armed_s + (max(0., wall - armed_since) if armed_since is not None else 0.)
    return stats


def format_summary(s):
    rate = s["realtime_factor"]
    speed = f"{rate:.3f}×" if rate is not None else "未知"
    dropped = s["dropped"] if s["dropped"] is not None else "未知"
    start, end = s["start_xy"], s["end_xy"]
    lines = [
        f'{s["frames"]} 帧，仿真 {s["sim_s"]:.2f} s，实际 {s["wall_s"]:.2f} s，实时率 {speed}',
        f'平面里程 {s["distance_m"]:.2f} m，起点 ({start[0]:.2f}, {start[1]:.2f}) m，'
        f'终点 ({end[0]:.2f}, {end[1]:.2f}) m',
        f'峰值速度 {s["peak_speed_mps"]:.3f} m/s，加速度 {s["peak_accel_mps2"]:.2f} m/s²，'
        f'偏航角速度 {s["peak_wz_rad_s"]:.3f} rad/s',
        f'记录队列丢弃 {dropped} 条，超过 {s["gap_threshold_ms"]} ms 的帧间隔 {s["gaps"]} 处，'
        f'最长间隔 {s["max_gap_s"]*1000:.1f} ms，分段 {s["breaks"]} 处',
    ]
    settings = []
    if "control_rate_hz" in s:
        settings.append(f'控制频率 {s["control_rate_hz"]} Hz')
    if "mhe" in s:
        settings.append("MHE 开启" if s["mhe"] else "MHE 关闭")
    if "mhe_correction" in s:
        settings.append(f'修正项 {s["mhe_correction"]}')
    if "steer_load_nm" in s:
        loads = "、".join(f"{value:+g}" for value in s["steer_load_nm"])
        settings.append(f"转向恒定负载（左前、左后、右后、右前）{loads} N·m")
    if settings:
        lines.append("，".join(settings))
    if s["transitions"]:
        lines.append(f'Manager 初始状态及切换共 {len(s["transitions"])} 条，累计使能 {s["armed_s"]:.2f} s')
    if s["tracking_frames"]:
        lines.append(f'车体速度跟踪均方根误差 {s["velocity_rmse_mps"]:.3f} m/s、'
                     f'{s["wz_rmse_rad_s"]:.3f} rad/s，有效 {s["tracking_frames"]} 帧')
    else:
        lines.append("没有有效的使能速度指令，跳过跟踪误差")
    if s["physics_frames"]:
        lines.append(f'物理遥测 {s["physics_frames"]} 帧，最长控制周期 {s["period_max_ms"]:.3f} ms，'
                     f'非支撑接触 {s["collision_steps"]} 步，单点法向力峰值 {s["collision_peak_n"]:.1f} N')
        if "peak_slip_mps" in s:
            lines.append(f'轮胎接触滑移速率峰值 {s["peak_slip_mps"]:.3f} m/s'
                         f'（{s["peak_slip_wheel"]}，仿真时间 {s["peak_slip_t"]:.3f} s）')
        if "downward_wheel_contacts" in s:
            lines.append(f'ccd_tolerance={s["ccd_tolerance"]:g}，'
                         f'轮胎受到向下法向力的接触点累计 {s["downward_wheel_contacts"]} 个')
        if "peak_contact" in s:
            contact = s["peak_contact"]
            vec = ", ".join(f"{n:.4f}" for n in contact["normal"])
            lines.append(f'峰值物理步结束于 {contact["time"]:.3f} s，'
                         f'{contact["a"]} → {contact["b"]}，世界系法线 ({vec})')
        elif s["collision_peak_n"] > 0:
            lines.append(f'接触力峰值所在采样区间结束于仿真时间 {s["collision_peak_n_t"]:.3f} s')
    else:
        lines.append("无物理遥测，无法判断接触力和轮胎滑移")
    if "suspension_m" in s:
        lines.append("全程" + travel_text(s["suspension_m"]))
    if "ridge" in s:
        lines.append(s["ridge"])
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="离线分析 K2 驾驶记录")
    parser.add_argument("path", type=Path)
    parser.add_argument("--csv", type=Path, help="新建逐帧 CSV")
    parser.add_argument("--ridge", action="store_true", help="单独统计自动横移复测的 D 段")
    args = parser.parse_args()
    try:
        print(format_summary(summarize(args.path, args.csv, args.ridge)))
    except (OSError, sqlite3.Error, struct.error, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
