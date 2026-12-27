"""机械臂六轴反馈、遥操作请求和主从位置差。"""

import numpy as np

from arm.record import ArmRecorder
from engibot_analysis_base.analysis import AnalysisBase
from engibot_analysis_base.metrics import rmse


MODE_HOLD = 1
MODE_GRAVITY = 3
MODE_TELEOP = 4
MODE_JOINT_FOLLOW = 5


class ArmAnalysis(AnalysisBase):
    mechanism = "arm"

    def read_data(self):
        self.mode = self.signal("arm_mode", "control")
        self.pos, self.vel, self.effort = {}, {}, {}
        for joint in ArmRecorder.joints:
            self.pos[joint] = self.signal(f"{joint}_pos")
            self.vel[joint] = self.signal(f"{joint}_vel")
            self.effort[joint] = self.signal(f"{joint}_eff")

        self.leader, self.twist = {}, {}
        if (self.mode == MODE_JOINT_FOLLOW).any():
            for joint in ArmRecorder.joints:
                self.leader[joint] = self.signal(f"{joint}_pos", "leader")
        if (self.mode == MODE_TELEOP).any():
            for name in ("vx", "vy", "vz", "wx", "wy", "wz"):
                self.twist[name] = self.signal(name, "control")

    def calculate(self):
        # 主臂角度与控制器插值目标有别。
        follow = self.mode == MODE_JOINT_FOLLOW
        self.follow_err = {}
        for joint, leader in self.leader.items():
            self.follow_err[joint] = np.where(follow, leader - self.pos[joint], np.nan)

    def plot(self):
        t = self.time
        fig, ax = self.subplots(4)
        ax[0].step(t, self.mode, where="post", label="arm_mode")
        ax[0].set_ylabel("Requested mode")
        for joint in ArmRecorder.joints:
            ax[1].plot(t, self.pos[joint], label=joint)
            ax[2].plot(t, self.vel[joint], label=joint)
            ax[3].plot(t, self.effort[joint], label=joint)
        ax[1].set_ylabel("Angle [rad]")
        ax[2].set_ylabel("Rate [rad/s]")
        ax[3].set_ylabel("Effort [N m]")
        self.save(fig, "joints.png")

        if any(np.isfinite(err).any() for err in self.follow_err.values()):
            fig, ax = self.subplots(1)
            for joint, err in self.follow_err.items():
                ax[0].plot(t, err, label=joint)
            ax[0].set_ylabel("Leader - arm [rad]")
            self.save(fig, "follow.png")

        teleop = self.mode == MODE_TELEOP
        if teleop.any():
            fig, ax = self.subplots(2)
            for i, names in enumerate([("vx", "vy", "vz"), ("wx", "wy", "wz")]):
                for name in names:
                    cmd = self.twist[name]
                    ax[i].plot(t, np.where(teleop, cmd, np.nan), "--", label=name)
            ax[0].set_ylabel("Request [m/s]")
            ax[1].set_ylabel("Request [rad/s]")
            self.save(fig, "teleop.png")

    def analyze(self):
        for joint, err in self.follow_err.items():
            valid = err[np.isfinite(err)]
            self.metric(f"{joint}_follow_count", len(valid), "samples")
            if len(valid):
                self.metric(f"{joint}_follow_rmse", rmse(valid), "rad")
            else:
                self.note(f"{joint} 跟随请求期间缺少主从位置配对。")

        modes = [(MODE_HOLD, "hold"), (MODE_GRAVITY, "gravity"), (MODE_TELEOP, "teleop")]
        for mode, name in modes:
            mask = self.mode == mode
            if mask.any():
                for joint in ArmRecorder.joints:
                    self.summarize(f"{joint}_{name}_vel", self.vel[joint][mask], "rad/s")


def main():
    ArmAnalysis().run()


if __name__ == "__main__":
    main()
