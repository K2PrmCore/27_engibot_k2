"""发射机构关节状态和云台模式分析，仅读取录波。"""

import numpy as np

from engibot_analysis_base.analysis import AnalysisBase
from engibot_analysis_base.metrics import rmse
from shooter.record import ShooterRecorder


MODE_VELOCITY = 2
MODE_GRAVITY = 3
HEAD = ("pitch", "yaw")


class ShooterAnalysis(AnalysisBase):
    mechanism = "shooter"

    def read_data(self):
        self.mode = self.signal("shooter_mode", "control")
        self.fire_mode = self.signal("shooter_fire_mode", "control")
        self.pos, self.rate_cmd, self.rate, self.effort = {}, {}, {}, {}
        for axis in HEAD:
            self.pos[axis] = self.signal(f"shooter_{axis}_joint_pos")
            self.rate_cmd[axis] = self.signal(f"shooter_{axis}_rate", "control")
            self.rate[axis] = self.signal(f"shooter_{axis}_joint_vel")
            self.effort[axis] = self.signal(f"shooter_{axis}_joint_eff")
        self.aux_rate = {joint: self.signal(f"{joint}_vel") for joint in ShooterRecorder.joints[2:]}

    def calculate(self):
        velocity = self.mode == MODE_VELOCITY
        self.rate_err = {}
        for axis in HEAD:
            error = self.rate_cmd[axis] - self.rate[axis]
            self.rate_err[axis] = np.where(velocity, error, np.nan)

    def plot(self):
        t = self.time
        fig, ax = self.subplots(5)
        ax[0].step(t, self.mode, where="post", label="shooter_mode")
        ax[0].set_ylabel("Requested mode")
        for i, axis in enumerate(HEAD):
            ax[1].plot(t, self.pos[axis], label=axis)
            ax[i + 2].plot(t, self.rate_cmd[axis], "--", label="Request")
            ax[i + 2].plot(t, self.rate[axis], label="Feedback")
            ax[i + 2].set_ylabel(f"{axis} [rad/s]")
            ax[4].plot(t, self.effort[axis], label=axis)
        ax[1].set_ylabel("Angle [rad]")
        ax[4].set_ylabel("Effort [N m]")
        self.save(fig, "head.png")

        fig, ax = self.subplots(4)
        ax[0].step(t, self.fire_mode, where="post", label="shooter_fire_mode")
        ax[0].set_ylabel("Requested mode")
        for i, (joint, rate) in enumerate(self.aux_rate.items(), start=1):
            ax[i].plot(t, rate, label=joint)
            ax[i].set_ylabel("Rate [rad/s]")
        self.save(fig, "feedback.png")

    def analyze(self):
        gravity = self.mode == MODE_GRAVITY
        for axis in HEAD:
            error = self.rate_err[axis]
            valid = error[np.isfinite(error)]
            self.metric(f"{axis}_rate_count", len(valid), "samples")
            if len(valid):
                self.metric(f"{axis}_rate_rmse", rmse(valid), "rad/s")
            else:
                self.note(f"{axis} 缺少速度模式下的成对数据，跳过 RMSE。")
            if gravity.any():
                self.summarize(f"{axis}_gravity_effort", self.effort[axis][gravity], "N m")

        for joint, rate in self.aux_rate.items():
            self.metric(f"{joint}_vel_count", np.isfinite(rate).sum(), "samples")


def main():
    ShooterAnalysis().run()


if __name__ == "__main__":
    main()
