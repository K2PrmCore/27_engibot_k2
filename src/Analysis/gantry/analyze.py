"""龙门双轴速度分析。新增机构时，从这四个方法开始改。"""

import numpy as np

from engibot_analysis_base.analysis import AnalysisBase
from engibot_analysis_base.metrics import rmse


MODE_VELOCITY = 2


class GantryAnalysis(AnalysisBase):
    mechanism = "gantry"

    def read_data(self):
        self.mode = self.signal("gantry_mode", "control")
        self.vx_cmd = self.signal("gantry_vx", "control")
        self.vy_cmd = self.signal("gantry_vy", "control")

        self.x = self.signal("gantry_x_joint_pos")
        self.y = self.signal("gantry_y_joint_pos")
        self.vx = self.signal("gantry_x_joint_vel")
        self.vy = self.signal("gantry_y_joint_vel")

    def calculate(self):
        # 只比较请求速度模式的帧。保留 NaN 断点，避免跨模式连线。
        velocity = self.mode == MODE_VELOCITY
        self.vx_err = np.where(velocity, self.vx_cmd - self.vx, np.nan)
        self.vy_err = np.where(velocity, self.vy_cmd - self.vy, np.nan)

    def plot(self):
        t = self.time
        fig, ax = self.subplots(5)
        ax[0].step(t, self.mode, where="post", label="gantry_mode")
        ax[0].set_ylabel("Requested mode")

        ax[1].plot(t, self.x, label="x")
        ax[1].plot(t, self.y, label="y")
        ax[1].set_ylabel("Position [u]")

        ax[2].plot(t, self.vx_cmd, "--", label="Request")
        ax[2].plot(t, self.vx, label="Feedback")
        ax[2].set_ylabel("vx [u/s]")

        ax[3].plot(t, self.vy_cmd, "--", label="Request")
        ax[3].plot(t, self.vy, label="Feedback")
        ax[3].set_ylabel("vy [u/s]")

        ax[4].plot(t, self.vx_err, label="vx_err")
        ax[4].plot(t, self.vy_err, label="vy_err")
        ax[4].set_ylabel("Error [u/s]")
        self.save(fig, "velocity.png")

    def analyze(self):
        for name, error in [("vx", self.vx_err), ("vy", self.vy_err)]:
            valid = error[np.isfinite(error)]
            self.metric(f"{name}_count", len(valid), "samples")
            if len(valid):
                self.metric(f"{name}_rmse", rmse(valid), "u/s")
            else:
                self.note(f"{name} 缺少速度模式下的成对数据，跳过 RMSE。")


def main():
    GantryAnalysis().run()


if __name__ == "__main__":
    main()
