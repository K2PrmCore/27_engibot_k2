from engibot_analysis_base.recorder import RecorderBase


class GimbalRecorder(RecorderBase):
    mechanism = "gimbal"
    joints = ("gimbal_yaw_joint",)

    def read_control(self, msg):
        return {
            "gimbal_mode": msg.gimbal_mode,
            "gimbal_yaw_rate": msg.gimbal_yaw_rate,
        }


def main():
    GimbalRecorder().run()


if __name__ == "__main__":
    main()
