"""底盘 MPC 的求解耗时、解龄和告警。日志是节流事件，不能当成控制周期。"""

import re

import numpy as np

from engibot_analysis_base.analysis import AnalysisBase


# 数字只用于事件图的纵坐标。状态码保留在独立的 status 列。
EVENTS = {
    1: "waiting",
    2: "solve_failed",
    3: "tracking_failed",
    4: "rampdown",
    5: "expired",
    6: "update_failed",
    7: "invalid_generation_or_solution",
}


def read_event(line):
    if "等待底盘 MPC 有效解" in line:
        return {"event": 1}

    failure = re.search(r"底盘 MPC 求解失败，状态码 (-?\d+)", line)
    if failure:
        return {"event": 2, "status": int(failure[1])}

    # 12 月 25 日版本的 DIAG solver 以 ms 打印，CSV 统一保存为 us。
    timing = re.search(r"DIAG solver: wait=([\d.]+)ms solve=([\d.]+)ms", line)
    if timing:
        return {"wait_us": float(timing[1]) * 1000, "solve_us": float(timing[2]) * 1000}

    age = re.search(r"\bage=(\d+(?:\.\d+)?)", line)
    if not age:
        return {}
    if "DIAG update_mpc" in line:
        # 旧版无解时，age 可能等于从时钟原点算起的几千秒。
        if "valid=1 gen_ok=1" not in line:
            return {"event": 7}
        return {"event": 6, "age_s": float(age[1])}
    if "底盘 MPC 跟踪力矩计算失败" in line:
        return {"event": 3, "age_s": float(age[1])}
    if "底盘 MPC 解过期" in line:
        return {"event": 5 if "退回失能" in line else 4, "age_s": float(age[1])}
    return {}


class MpcAnalysis(AnalysisBase):
    mechanism = "swerve"
    stream = "mpc"

    def parse_log(self, path):
        rows = []
        with path.open(encoding="utf-8", errors="replace") as file:
            for line in file:
                stamp = re.search(r"\[(\d+)\.(\d{1,9})\]", line)
                row = read_event(line)
                if stamp and row:
                    row["t_ns"] = int(stamp[1]) * 10**9 + int(stamp[2].ljust(9, "0"))
                    rows.append(row)
        if not rows:
            raise ValueError("没有带时间戳的 MPC 告警或 DIAG 耗时行，无法判断求解表现。")
        self.note("日志按告警或诊断行统计。节流会漏掉中间周期，不能推出超时率。")
        return rows

    def read_data(self):
        self.t = self.time
        self.solve_us = self.optional("solve_us")
        self.wait_us = self.optional("wait_us")
        self.age_s = self.optional("age_s")
        self.status = self.optional("status")
        self.event = self.optional("event")
        self.tracking_timeout_s = self.optional("tracking_timeout_s")
        self.solution_timeout_s = self.optional("solution_timeout_s")

    def calculate(self):
        self.solve_ms = self.solve_us / 1000
        self.wait_ms = self.wait_us / 1000
        self.age_ms = np.where(self.age_s >= 0, self.age_s * 1000, np.nan)

    def plot(self):
        panels = [
            ("Solve [ms]", self.solve_ms),
            ("Wait [ms]", self.wait_ms),
            ("Age [ms]", self.age_ms),
            ("Status", self.status),
            ("Event", self.event),
        ]
        panels = [(label, y) for label, y in panels if np.isfinite(y).any()]
        if not panels:
            raise ValueError("窗口中没有可用的 MPC 数据，请检查表头和时间范围。")

        fig, axes = self.subplots(len(panels))
        for ax, (label, y) in zip(axes, panels):
            ax.plot(self.t, y, ".")
            ax.set_ylabel(label)
            if y is self.event:
                ids = [code for code in EVENTS if np.any(y == code)]
                ax.set_yticks(ids, [EVENTS[code] for code in ids])
            if y is self.age_ms:
                for limit, name in [(self.tracking_timeout_s, "tracking"),
                                    (self.solution_timeout_s, "solution")]:
                    if np.isfinite(limit).any():
                        ax.plot(self.t, limit * 1000, "--", label=name)
        self.save(fig, "mpc.png")

    def analyze(self):
        for name, y in [("solve_ms", self.solve_ms), ("wait_ms", self.wait_ms),
                        ("age_ms", self.age_ms)]:
            if np.isfinite(y).any():
                self.summarize(name, y[np.isfinite(y)], "ms")
            else:
                self.note(f"没有 {name} 记录。")
        for code, name in EVENTS.items():
            count = np.count_nonzero(self.event == code)
            if count:
                self.metric(name, count, "rows")
        for code in np.unique(self.status[np.isfinite(self.status)]):
            self.metric(f"status_{int(code)}", np.count_nonzero(self.status == code), "rows")


def main():
    MpcAnalysis().run()


if __name__ == "__main__":
    main()
