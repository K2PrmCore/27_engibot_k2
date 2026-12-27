"""云台偏航角速度分析。"""

import numpy as np

from engibot_analysis_base.analysis import AnalysisBase
from engibot_analysis_base.metrics import rmse


MODE_HOLD = 1
MODE_VELOCITY = 2


class GimbalAnalysis(AnalysisBase):
    mechanism = "gimbal"

    def read_data(self):
        self.mode = self.signal("gimbal_mode", "control")
        self.yaw_rate_cmd = self.signal("gimbal_yaw_rate", "control")
        self.yaw = self.signal("gimbal_yaw_joint_pos")
        self.yaw_rate = self.signal("gimbal_yaw_joint_vel")
        self.effort = self.signal("gimbal_yaw_joint_eff")

    def calculate(self):
        velocity = self.mode == MODE_VELOCITY
        self.yaw_rate_err = np.where(velocity, self.yaw_rate_cmd - self.yaw_rate, np.nan)
        self.hold_rate = self.yaw_rate[self.mode == MODE_HOLD]

    def plot(self):
        t = self.time
        fig, ax = self.subplots(5)
        ax[0].step(t, self.mode, where="post", label="gimbal_mode")
        ax[0].set_ylabel("Requested mode")
        ax[1].plot(t, self.yaw, label="Yaw")
        ax[1].set_ylabel("Angle [rad]")
        ax[2].plot(t, self.yaw_rate_cmd, "--", label="Request")
        ax[2].plot(t, self.yaw_rate, label="Feedback")
        ax[2].set_ylabel("Yaw rate [rad/s]")
        ax[3].plot(t, self.yaw_rate_err, label="yaw_rate_err")
        ax[3].set_ylabel("Error [rad/s]")
        ax[4].plot(t, self.effort, label="Yaw")
        ax[4].set_ylabel("Effort [N m]")
        self.save(fig, "velocity.png")

    def analyze(self):
        valid = self.yaw_rate_err[np.isfinite(self.yaw_rate_err)]
        self.metric("yaw_rate_count", len(valid), "samples")
        if len(valid):
            self.metric("yaw_rate_rmse", rmse(valid), "rad/s")
        else:
            self.note("缺少速度模式下的偏航请求或反馈，跳过 RMSE。")
        if np.isfinite(self.hold_rate).any():
            self.summarize("hold_yaw_rate", self.hold_rate, "rad/s")


def main():
    GimbalAnalysis().run()


if __name__ == "__main__":
    main()
