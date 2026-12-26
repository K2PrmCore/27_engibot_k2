from engibot_analysis_base.recorder import RecorderBase


class SwerveRecorder(RecorderBase):
    mechanism = "swerve"
    # 与控制器顺序一致，每组均为 FL、RL、RR、FR。
    joints = (
        "front_left_wheel2steer_joint",
        "rear_left_wheel2steer_joint",
        "rear_right_wheel2steer_joint",
        "front_right_wheel2steer_joint",
        "front_left_steer2dummy_joint",
        "rear_left_steer2dummy_joint",
        "rear_right_steer2dummy_joint",
        "front_right_steer2dummy_joint",
    )

    def configure(self):
        from sensor_msgs.msg import Imu

        super().configure()
        self.subscribe("imu", Imu, "/chassis/imu", self.read_imu)

    def read_control(self, msg):
        twist = msg.chassis_twist
        return {
            "swerve_mode": msg.swerve_mode,
            "vx": twist.linear.x,
            "vy": twist.linear.y,
            "wz": twist.angular.z,
        }

    def read_imu(self, msg):
        # 当前 chassis_imu 只发布 dummy_link 的偏航角速度。
        return {"gyro_wz": msg.angular_velocity.z}


def main():
    SwerveRecorder().run()


if __name__ == "__main__":
    main()
