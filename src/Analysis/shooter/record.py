from engibot_analysis_base.recorder import RecorderBase


class ShooterRecorder(RecorderBase):
    mechanism = "shooter"
    joints = (
        "shooter_pitch_joint",
        "shooter_yaw_joint",
        "shooter_fric_left_joint",
        "shooter_fric_right_joint",
        "shooter_trigger_joint",
    )

    def read_control(self, msg):
        return {
            "shooter_mode": msg.shooter_mode,
            "shooter_pitch_rate": msg.shooter_pitch_rate,
            "shooter_yaw_rate": msg.shooter_yaw_rate,
            "shooter_fire_mode": msg.shooter_fire_mode,
        }


def main():
    ShooterRecorder().run()


if __name__ == "__main__":
    main()
