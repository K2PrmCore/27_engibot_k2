"""四轮底盘。按指令分段，分别看稳态、动作起点和振荡频率。"""

import csv

import numpy as np

from engibot_analysis_base.analysis import AnalysisBase
from engibot_analysis_base.metrics import rmse, segments, spectrum
from engibot_analysis_base.plotting import COLORS


MODE_VELOCITY = 2
WHEELS = {"FL": "front_left", "RL": "rear_left", "RR": "rear_right", "FR": "front_right"}


class SwerveAnalysis(AnalysisBase):
    mechanism = "swerve"

    def read_data(self):
        # 旧录波把最近一帧指令写在每一行关节反馈旁。
        legacy = self.has_signal("mode")
        control = None if legacy else "control"
        self.mode = self.signal("mode" if legacy else "swerve_mode", control)
        self.vx_cmd = self.signal("vx", control)
        self.vy_cmd = self.signal("vy", control)
        self.wz_cmd = self.signal("wz", control)
        self.wz = None if legacy else self.signal("gyro_wz", "imu")

        self.pos, self.vel, self.eff, self.drive = {}, {}, {}, {}
        for wheel, name in WHEELS.items():
            self.pos[wheel] = self.signal(f"{name}_steer2dummy_joint_pos")
            self.vel[wheel] = self.signal(f"{name}_steer2dummy_joint_vel")
            self.eff[wheel] = self.signal(f"{name}_steer2dummy_joint_eff")
            self.drive[wheel] = self.signal(f"{name}_wheel2steer_joint_vel")
        if not any(np.isfinite(v).any() for v in self.vel.values()):
            raise ValueError("没有转向角速度反馈，请检查关节名称和实验数据")

    def calculate(self):
        self.active = self.mode == MODE_VELOCITY
        known = np.isfinite(self.vx_cmd) & np.isfinite(self.vy_cmd) & np.isfinite(self.wz_cmd)
        move = (self.vx_cmd != 0) | (self.vy_cmd != 0)
        turn = self.wz_cmd != 0
        self.conditions = {
            "rest": self.active & known & ~move & ~turn,
            "rotate": self.active & known & ~move & turn,
            "translate": self.active & known & move & ~turn,
            "mixed": self.active & known & move & turn,
        }
        self.parts = {}
        self.steady = None
        t = self.time
        gap = 3 * np.median(np.diff(t)) if len(t) > 1 else 0
        for name, mask in self.conditions.items():
            self.parts[name] = segments(mask, t, gap)

        # 取首个连续两秒的零指令段，跳过前 0.5 s。统一复测窗口长度。
        for part in self.parts["rest"]:
            dt = t[part] - t[part.start]
            if dt[-1] >= 2.0:
                self.steady = np.arange(part.start, part.stop)[(dt >= 0.5) & (dt < 2.0)]
                break

    def plot(self):
        t = self.time
        fig, ax = self.subplots(7)
        ax[0].step(t, self.mode, where="post", label="swerve_mode")
        ax[0].set_ylabel("Requested mode")
        ax[1].plot(t, self.vx_cmd, "--", label="vx")
        ax[1].plot(t, self.vy_cmd, "--", label="vy")
        ax[1].set_ylabel("Request [m/s]")
        ax[2].plot(t, self.wz_cmd, "--", label="wz request")
        if self.wz is not None and np.isfinite(self.wz).any():
            ax[2].plot(t, self.wz, label="IMU")
        ax[2].set_ylabel("Yaw rate [rad/s]")
        self.plot_steering(ax[3:6], slice(None))
        for wheel in WHEELS:
            ax[6].plot(t, self.drive[wheel], label=wheel)
        ax[6].set_ylabel("Wheel [rad/s]")
        self.save(fig, "overview.png")

        for name, parts in self.parts.items():
            if not parts:
                continue
            part = max(parts, key=lambda p: t[p.stop - 1] - t[p.start])
            zoom = slice(part.start, min(part.stop, np.searchsorted(t, t[part.start] + 1.5)))
            fig, ax = self.subplots(3)
            self.plot_steering(ax, zoom)
            ax[0].set_title(f"{name} / first 1.5 s of longest segment")
            self.save(fig, f"{name}_zoom.png")
            if t[part.stop - 1] - t[part.start] >= 1:
                self.plot_spectrum(name, part)

    def plot_steering(self, axes, part):
        for ax, series, label in zip(axes, (self.pos, self.vel, self.eff),
                                     ("Steer [rad]", "Steer [rad/s]", "Effort [N m]")):
            for wheel in WHEELS:
                ax.plot(self.time[part], series[wheel][part], label=wheel, linewidth=1)
            ax.set_ylabel(label)

    def plot_spectrum(self, name, part):
        t = self.time[part]
        curves = {}
        for wheel in WHEELS:
            try:
                curves[wheel] = spectrum(t, self.vel[wheel][part])
            except ValueError as exc:
                self.note(f"{name} {wheel} 跳过频谱计算，{exc}")
        if not curves:
            return

        fig, (ax,) = self.subplots(1)
        for wheel, color in zip(WHEELS, COLORS):
            if wheel not in curves:
                continue
            frequency, amplitude = curves[wheel]
            ax.plot(frequency, amplitude, color=color, label=wheel)
            peak = np.argmax(amplitude[1:]) + 1
            prefix = f"{name}_{wheel}"
            self.metric(f"{prefix}_peak_hz", frequency[peak] if amplitude[peak] else np.nan, "Hz")
            self.metric(f"{prefix}_peak_amp", amplitude[peak], "rad/s")
        ax.set_xlabel("Frequency [Hz]")
        ax.set_ylabel("Steer amplitude [rad/s]")
        ax.set_title(f"{name} / {t[0]:.3f} - {t[-1]:.3f} s")
        self.save(fig, f"{name}_spectrum.png")
        self.note(f"{name} 频谱取 {t[0]:.3f}～{t[-1]:.3f} s。最大谱线需结合幅值判断。")

    def analyze(self):
        self.note("分段依据是 Manager 的速度请求。实际控制器状态需要另查诊断数据。")
        self.metric("mode2_samples", self.active.sum(), "count")
        if not self.active.any():
            self.note("窗口中无速度模式请求，未计算速度模式指标。")
            return
        with (self.output / "segments.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["condition", "start_s", "end_s", "samples"])
            for name, parts in self.parts.items():
                self.metric(f"{name}_samples", self.conditions[name].sum(), "count")
                for part in parts:
                    t = self.time[part]
                    writer.writerow([name, t[0], t[-1], t.size])

        if self.steady is not None:
            t = self.time[self.steady]
            self.note(f"零指令对比窗口 {t[0]:.4f}～{t[-1]:.4f} s，共 {len(t)} 帧。")
        if self.wz is not None:
            error = (self.wz_cmd - self.wz)[self.active]
            self.metric("wz_rmse", rmse(error), "rad/s")
            self.metric("wz_count", np.isfinite(error).sum(), "count")
        for wheel in WHEELS:
            self.summarize(f"{wheel}_steer_vel", self.vel[wheel][self.active], "rad/s")
            self.summarize(f"{wheel}_steer_eff", self.eff[wheel][self.active], "N m")
            self.summarize(f"{wheel}_drive_vel", self.drive[wheel][self.active], "rad/s")
            if self.steady is not None:
                self.summarize(f"{wheel}_steady_vel", self.vel[wheel][self.steady], "rad/s")


def main():
    SwerveAnalysis().run()


if __name__ == "__main__":
    main()
