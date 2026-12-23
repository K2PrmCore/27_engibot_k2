# K2 实机底盘 IMU

单独启动 `ros2 launch chassis_imu chassis_imu.launch.py imu_port:=/dev/imu`。需整车 joint_state_broadcaster 在 /joint_states 提供 gimbal_yaw_joint 速度。固定六轴臂与仿真不启动此节点。不要并行运行旧 Yesense 发布器。

vendor 取自 27_engibot_ref/ros2_ws/src/yesense_ros2 的 serial_ros2（serial 1.2.1，William Woodall 等）与 yesense_std_ros2（YESENSE 1.0.0），沿用原 Apache-2.0 许可和 Linux 串口、解码实现。串口按 robot_bringup/launch/swerve_gimbal_arm_test_k2.launch.py 使用 460800 8N1。按 robot_controller/src/swerve/swerve_mpc_controller.cpp:107–109,393–394 将云台 IMU 的正 Z 角速度由度每秒转为 rad/s 并减关节速度。/chassis/imu 为 sensor_msgs/Imu，SensorDataQoS 深度 1，ROS 解码时刻，仅 dummy_link 偏航角速度有效。未做硬件时间同步。需核对实际安装轴向、串口权限、关节广播延迟。MHE 云台加速度输入保持关闭。
