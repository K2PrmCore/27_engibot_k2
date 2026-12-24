std_msgs/Header header

# 共享机构模式常量；各机构只接受自身允许的模式集合。
uint8 MODE_DISABLED=0
uint8 MODE_HOLD=1
uint8 MODE_VELOCITY=2
uint8 MODE_GRAVITY=3
uint8 MODE_TELEOP=4
uint8 MODE_JOINT_FOLLOW=5

# Manager 同拍发布的唯一原子控制命令：身份 + 授权代次 + 每机构显式模式/物理量。
uint64 manager_session
uint64 sequence
uint64 authorization_generation
string source

# Swerve：MODE_VELOCITY 时有效；车体系 dummy_link，m/s、rad/s。
uint8 swerve_mode
geometry_msgs/Twist chassis_twist

# Gimbal：MODE_HOLD 锁存实测 yaw；MODE_VELOCITY 使用 yaw_rate（rad/s）。
uint8 gimbal_mode
float64 gimbal_yaw_rate

# Arm：MODE_HOLD/GRAVITY/TELEOP/JOINT_FOLLOW；base_link，m/s、rad/s。
uint8 arm_mode
geometry_msgs/Twist arm_twist

# Gantry：MODE_HOLD 锁存实测位置；MODE_VELOCITY 使用物理速度（对应龙门轴坐标/秒）。
uint8 gantry_mode
float64 gantry_vx
float64 gantry_vy

# Shooter：MODE_HOLD 锁存发射头 pitch/yaw 并停火；MODE_VELOCITY 控制发射云台角速度（rad/s）与火控状态。
uint8 FIRE_STOP=0
uint8 FIRE_PRIME=1
uint8 FIRE_SINGLE=2
uint8 FIRE_BURST=3
uint8 shooter_mode
uint8 shooter_fire_mode
float64 shooter_pitch_rate
float64 shooter_yaw_rate
