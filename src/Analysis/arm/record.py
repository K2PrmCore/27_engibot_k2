from engibot_analysis_base.recorder import RecorderBase


class ArmRecorder(RecorderBase):
    mechanism = "arm"
    joints = ("joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6")

    def configure(self):
        super().configure()
        self.subscribe_joint_states("leader", "/leader_joint_states")

    def read_control(self, msg):
        twist = msg.arm_twist
        return {
            "arm_mode": msg.arm_mode,
            "vx": twist.linear.x,
            "vy": twist.linear.y,
            "vz": twist.linear.z,
            "wx": twist.angular.x,
            "wy": twist.angular.y,
            "wz": twist.angular.z,
        }


def main():
    ArmRecorder().run()


if __name__ == "__main__":
    main()
