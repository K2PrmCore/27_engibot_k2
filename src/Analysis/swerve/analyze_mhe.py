"""分开查看 MHE 求解、估计有效性和 MPC 采用情况。"""

import re
from collections import Counter

import numpy as np

from engibot_analysis_base.analysis import AnalysisBase


def read_fields(line, names):
    fields = re.findall(r"\b(\w+)=(-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", line)
    return {name: float(value) for name, value in fields if name in names}


class MheAnalysis(AnalysisBase):
    mechanism = "swerve"
    stream = "mhe"

    def parse_log(self, path):
        snapshots = []
        bench = []
        counts = Counter()

        with path.open(encoding="utf-8", errors="replace") as file:
            for line in file:
                # 控制器快照中 valid 含新鲜度判断，applied 来自 MPC。
                if "车辆 MHE enabled=" in line:
                    stamp = re.search(r"\[(\d+)\.(\d{1,9})\]", line)
                    row = read_fields(line, ("enabled", "status", "valid", "age_s",
                                             "identified", "applied", "parameters"))
                    if stamp and ("valid" in row or row.get("enabled") == 0):
                        row["t_ns"] = int(stamp[1]) * 10**9 + int(stamp[2].ljust(9, "0"))
                        snapshots.append(row)

                # bench_mhe 的 t 是试验相对时间，不与 ROS 时间拼接。
                elif "seq=" in line and "solve_us=" in line:
                    row = read_fields(line, ("t", "valid", "samples", "status", "solve_us", "rms"))
                    if "t" in row and "solve_us" in row:
                        row["t_ns"] = round(row.pop("t") * 1e9)
                        bench.append(row)

                tag = re.search(r"\[(SUB|MV3|RST|INV|SAVE|MHE DIAG)\]", line)
                if tag:
                    counts[tag[1]] += 1

        if counts:
            summary = "，".join(f"{name} {count} 行" for name, count in counts.items())
            self.note(f"整个文件的节流打印（不分时间窗）含 {summary}。")
        if snapshots and bench:
            raise ValueError("ROS 快照和 bench 使用不同时间基准，请分成两个文件。")
        if snapshots:
            self.note("ROS 每 2 s 输出一条控制器快照。计数只反映打印时刻。")
            return snapshots
        if bench:
            self.note("bench 按打印行采样，valid 属于求解结果，未观测控制器是否采用。")
            return bench
        if counts:
            self.note("仅有分散的节流打印，无法绘制统一的 MHE 时间曲线。")
            return []
        raise ValueError("未找到 MHE 快照、bench 耗时或 MHE 诊断行。")

    def read_data(self):
        self.t = self.time
        self.solve_us = self.optional("solve_us")
        self.age_s = self.optional("age_s")
        self.samples = self.optional("samples")
        self.valid = self.optional("valid")
        self.applied = self.optional("applied")
        self.enabled = self.optional("enabled")
        self.status = self.optional("status")
        self.identified = self.optional("identified")
        self.parameters = self.optional("parameters")
        self.rms = self.optional("rms")

    def calculate(self):
        self.solve_ms = self.solve_us / 1000
        # observer 未取得估计时打印 -1，此时没有可统计的年龄。
        self.age_ms = np.where(self.age_s >= 0, self.age_s * 1000, np.nan)

    def plot(self):
        panels = [
            ("Enabled", self.enabled),
            ("Solve [ms]", self.solve_ms),
            ("Samples", self.samples),
            ("Status", self.status),
            ("Valid", self.valid),
            ("Age [ms]", self.age_ms),
            ("Applied", self.applied),
            ("Identified", self.identified),
            ("Parameters", self.parameters),
            ("Residual RMS", self.rms),
        ]
        panels = [(label, y) for label, y in panels if np.isfinite(y).any()]
        if not panels:
            raise ValueError("窗口中没有可用的 MHE 数据，请检查表头和时间范围。")

        fig, axes = self.subplots(len(panels))
        for ax, (label, y) in zip(axes, panels):
            ax.plot(self.t, y, ".")
            ax.set_ylabel(label)
            if label in ("Enabled", "Valid", "Applied"):
                ax.set_yticks([0, 1])
                ax.set_ylim(-0.15, 1.15)
        self.save(fig, "mhe.png")

    def analyze(self):
        for name, y, unit in [("solve_ms", self.solve_ms, "ms"),
                              ("age_ms", self.age_ms, "ms"),
                              ("samples", self.samples, "samples"),
                              ("residual_rms", self.rms, "")]:
            if np.isfinite(y).any():
                self.summarize(name, y[np.isfinite(y)], unit)
        for name, y in [("enabled", self.enabled), ("valid", self.valid),
                        ("applied", self.applied), ("status", self.status)]:
            for value in np.unique(y[np.isfinite(y)]):
                self.metric(f"{name}_{int(value)}", np.count_nonzero(y == value), "rows")
        if not np.isfinite(self.applied).any():
            self.note("没有 applied 记录，不能判断 MPC 是否采用估计。")
        if not np.isfinite(self.solve_ms).any():
            self.note("没有求解耗时记录，估计年龄不能替代求解耗时。")


def main():
    MheAnalysis().run()


if __name__ == "__main__":
    main()
