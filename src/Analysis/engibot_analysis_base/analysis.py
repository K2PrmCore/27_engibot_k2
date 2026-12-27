"""离线分析入口。主话题保留原采样点，其他话题向前查找最近一帧。"""

import argparse
import csv
from pathlib import Path

import numpy as np
import yaml

from .metrics import stats
from . import plotting


EXPERIMENTS = Path(__file__).resolve().parents[1] / "experiments"


def read_csv(path):
    with path.open(newline="", encoding="utf-8-sig") as file:
        return list(csv.DictReader(file))


def timestamps(rows):
    try:
        t_ns = np.array([int(row["t_ns"]) for row in rows], dtype=np.int64)
    except (KeyError, ValueError, TypeError) as exc:
        raise ValueError("输入需要整数时间列 t_ns（纳秒）") from exc
    if np.any(np.diff(t_ns) < 0):
        raise ValueError("时间戳倒退，请按设备会话分开分析")
    return t_ns


def align(t_ns, other_ns, values, max_age_s):
    """只使用当时已经收到的值。早于第一帧或超过时限的样本保留空缺。"""
    output = np.full(t_ns.size, np.nan)
    index = np.searchsorted(other_ns, t_ns, side="right") - 1
    if not other_ns.size:
        return output
    valid = (index >= 0) & (t_ns - other_ns[index] <= max_age_s * 1e9)
    output[valid] = values[index[valid]]
    return output


class AnalysisBase:
    stream = "joint_states"
    subplots = staticmethod(plotting.subplots)

    def run(self):
        parser = argparse.ArgumentParser(description=f"{self.mechanism} / {self.stream} 离线分析")
        source = parser.add_mutually_exclusive_group(required=True)
        source.add_argument("--run", type=int, help="机构内的实验编号，例如 001")
        source.add_argument("--csv", type=Path, help="独立 CSV，支持旧版底盘录波")
        if hasattr(self, "parse_log"):
            source.add_argument("--log", type=Path, help="已有日志文件")
        parser.add_argument("--start", type=float, default=0.0, help="起点，单位 s")
        parser.add_argument("--end", type=float, default=np.inf, help="终点，单位 s，含端点")
        parser.add_argument("--max-age", type=float, default=0.1, help="辅助话题对齐最大间隔，单位 s")
        parser.add_argument("--out", type=Path, help="指定本次分析的输出目录")
        args = parser.parse_args()
        if not (0 <= args.start < args.end and 0 < args.max_age < np.inf):
            parser.error("要求 0 ≤ start < end，max-age 为有限正数")
        self.notes = []
        self.metrics = {}
        self.figures = []
        self.tables = {}
        self.max_age = args.max_age
        try:
            self.load(args)
            if self.time.size:
                self.check_timing()
                self.read_data()
                self.calculate()
                self.plot()
                if self.stream == "joint_states" and self.data:
                    self.plot_inputs()
                self.analyze()
            self.write_report()
        except (OSError, ValueError, yaml.YAMLError) as exc:
            parser.error(str(exc))

    def load(self, args):
        root = EXPERIMENTS / self.mechanism
        start_ns = None
        self.data = None
        if args.run is not None:
            run = root / f"{args.run:03d}"
            self.data = run / "data"
            path = self.data / f"{self.stream}.csv"
            manifest = run / "experiment.yaml"
            if manifest.exists():
                info = yaml.safe_load(manifest.read_text())
                start_ns = info.get("start_ns")
                for key in ("name", "condition", "changes", "git_commit"):
                    if info.get(key):
                        self.note(f"{key} = {info[key]}")
        else:
            path = args.csv or args.log
            run = root / "imported" / path.stem

        output = run if self.stream == "joint_states" else run / self.stream
        if args.start or np.isfinite(args.end):
            output = output / f"window_{args.start:g}_{args.end:g}"
        self.output = args.out or output
        self.source = path.resolve()
        self.output.mkdir(parents=True, exist_ok=True)
        self.time = np.array([])
        if getattr(args, "log", None):
            rows = self.parse_log(path)
            if not rows:
                return
        else:
            if not path.is_file():
                raise ValueError(f"找不到 {path}。请检查实验编号和数据源，内部诊断量需另行提供。")
            rows = read_csv(path)
            if not rows:
                raise ValueError(f"{path} 没有采样数据")

        t_ns = timestamps(rows)
        if start_ns is None:
            start_ns = t_ns[0]
        time = (t_ns - start_ns) / 1_000_000_000
        selected = (time >= args.start) & (time <= args.end)
        if not selected.any():
            raise ValueError(f"窗口内无样本，可用范围 {time[0]:.6f}～{time[-1]:.6f} s")
        self.time = time[selected]
        self.t_ns = t_ns[selected]
        window = [row for row, keep in zip(rows, selected) if keep]
        self.tables[self.stream] = (self.t_ns, window)
        self.columns = {key for row in window for key in row}

    def has_signal(self, name):
        return name in self.columns

    def optional(self, name):
        return self.signal(name) if self.has_signal(name) else np.full(self.time.shape, np.nan)

    def signal(self, name, stream=None, max_age=None):
        stream = stream or self.stream
        if self.data is None and self.has_signal(name):
            stream = self.stream
        if stream not in self.tables:
            path = self.data / f"{stream}.csv" if self.data else None
            rows = read_csv(path) if path and path.is_file() else []
            self.tables[stream] = (timestamps(rows), rows)
        t_ns, rows = self.tables[stream]
        if not rows:
            self.note(f"缺少 {stream} 话题数据")
            return np.full(self.time.shape, np.nan)
        try:
            values = np.array([np.nan if row.get(name) in (None, "") else row[name]
                               for row in rows], dtype=float)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{stream}.{name} 含非数值数据") from exc
        values[~np.isfinite(values)] = np.nan
        if stream != self.stream:
            age = self.max_age if max_age is None else max_age
            values = align(self.t_ns, t_ns, values, age)
        count = np.isfinite(values).sum()
        if not count:
            self.note(f"{stream}.{name} 在窗口内没有有效值")
        elif count < len(values):
            self.note(f"{stream}.{name} 有效样本 {count}/{len(values)}")
        return values

    def plot_inputs(self):
        """把操作、授权与请求放在一起。时间轴与机构图一致。"""
        panels = []
        for stream, label, names in [
            ("gamepad", "Left stick", ("left_stick_x", "left_stick_y")),
            ("gamepad", "Right stick", ("right_stick_x", "right_stick_y")),
            ("gamepad", "Buttons", ("buttons",)),
            ("manager_status", "Manager", ("online", "armed", "handover_blocked")),
            ("manager_status", "Scene", ("scene",)),
            ("control", "Requested mode", (self.mechanism + "_mode",)),
        ]:
            path = self.data / f"{stream}.csv"
            if path.exists() and path.stat().st_size:
                panels.append((stream, label, names))
        if len(panels) < 2:
            return
        fig, axes = self.subplots(len(panels))
        for ax, (stream, label, names) in zip(axes, panels):
            for name in names:
                ax.step(self.time, self.signal(name, stream), where="post", label=name)
            ax.set_ylabel(label)
        self.save(fig, "inputs.png")

    def check_timing(self):
        if self.data and self.stream == "joint_states":
            self.note(f"辅助话题使用不晚于反馈的最近一帧，超过 {self.max_age:g} s 留空。")
        self.metric("samples", len(self.time), "count")
        self.metric("start", self.time[0], "s")
        self.metric("end", self.time[-1], "s")
        if len(self.time) < 2:
            return
        dt = np.diff(self.t_ns) * 1e-6
        median = np.median(dt)
        self.metric("dt_median", median, "ms")
        self.metric("dt_p99", np.percentile(dt, 99), "ms")
        self.metric("dt_max", dt.max(), "ms")
        self.metric("repeated_timestamps", np.sum(dt == 0), "count")
        if median > 0:
            self.metric("gaps_over_2x_median", np.sum(dt > 2 * median), "count")
        self.note(f"相邻时间间隔中位数 {median:.3f} ms，最大值 {dt.max():.3f} ms")

    def note(self, message):
        if message not in self.notes:
            self.notes.append(message)
            print(message)

    def metric(self, name, value, unit=""):
        self.metrics[name] = (float(value), unit)

    def summarize(self, name, array, unit):
        for key, value in stats(array).items():
            self.metric(f"{name}_{key}", value, "count" if key == "count" else unit)

    def save(self, fig, filename):
        path = self.output / "figures" / filename
        plotting.save(fig, path)
        self.figures.append(path.relative_to(self.output))

    def write_report(self):
        lines = [f"# {self.mechanism} / {self.stream}", "", f"输入文件 `{self.source}`", ""]
        lines.extend(f"- {message}" for message in self.notes)
        for path in self.figures:
            lines.extend(["", f"![{path.stem}]({path})"])
        lines.extend(["", "| 指标 | 数值 | 单位 |", "|---|---:|---|"])
        with (self.output / "metrics.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["metric", "value", "unit"])
            for name, (value, unit) in self.metrics.items():
                number = f"{value:.10g}" if np.isfinite(value) else ""
                writer.writerow([name, number, unit])
                lines.append(f"| {name} | {number or '缺数据'} | {unit} |")
        (self.output / "REPORT.md").write_text("\n".join(lines) + "\n")
        print("结果", self.output / "REPORT.md")
