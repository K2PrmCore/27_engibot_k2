from engibot_analysis_base.recorder import RecorderBase


class GantryRecorder(RecorderBase):
    mechanism = "gantry"
    joints = ("gantry_x_joint", "gantry_y_joint")

    def read_control(self, msg):
        return {
            "gantry_mode": msg.gantry_mode,
            "gantry_vx": msg.gantry_vx,
            "gantry_vy": msg.gantry_vy,
        }


def main():
    GantryRecorder().run()


if __name__ == "__main__":
    main()
