# header.frame_id is engibot_manager/<manager session>.
std_msgs/Header header

# Operator intent codes. The C++ values are maintained once in
# input_interface/command_constants.hpp and checked against these
# message constants at compile time.
# OperatorCommand arm_mode is operator intent, not an arm execution mode. The
# upper arm controller maps arm_manual_control and arm_mode to the shared robot
# chain execution_mode:
#   arm_manual_control=false -> execution mode 3 (Hold)，与手动锁姿共用
#   ARM_LOCK=0 with arm_manual_control=true -> execution mode 3 (manual lock)
#   ARM_GRAVITY=1 with arm_manual_control=true -> execution mode 1 (gravity)
#   ARM_TELEOP=2 with arm_manual_control=true -> execution mode 2 (tracking)
# arm_epoch=0 means no executable upper reference for the arm. The upper arm
# controller clears its chain reference slots to NaN and sends no new
# execution_mode; execution mode 0 (release) is only an explicit encoding in
# the shared reference constants, not a frame guaranteed to be sent. Under a
# valid authorization, a missing or expired upper reference follows the lower
# arm state machine; lower motor revocation comes only from /robot/enable.
uint8 ARM_LOCK=0
uint8 ARM_GRAVITY=1
uint8 ARM_TELEOP=2
# 绝对关节跟随同样使用下层 Tracking=2，关节数据独立来自 JointState。
uint8 ARM_JOINT_FOLLOW=3

string source
# Channel epochs identify which Manager authorization generation each channel
# belongs to. Zero means no executable reference or authorization for that
# channel. Arm 清空参考槽，Gimbal 连续发零帧，Swerve 退出时发一次零帧。
# 电机授权独立读取 /robot/enable。
# ET08 right-stick ratios for Gantry are dimensionless in [-1, 1] with the
# original ET08 normalization/deadband: right_stick.y -> gantry_vx_ratio,
# right_stick.x -> gantry_vy_ratio, positive sign like the arm mapping. The
# left stick is not mapped to Gantry. No physical velocity limit or unit is
# defined here: the upper Gantry controller multiplies each ratio by that axis'
# physical velocity limit. With a valid nonzero gantry_epoch and
# gantry_manual_control=false the Gantry resolver selects Lock (position hold);
# with gantry_manual_control=true it selects Velocity. gantry_epoch=0 disables
# the channel.
# Validation contract: ratios are finite in [-1, 1]; arm_manual_control and
# gantry_manual_control are mutually exclusive; non-manual Gantry ratios must
# be zero and non-manual arm twist must be zero.
bool swerve_manual_control
bool gimbal_manual_control
bool arm_manual_control
bool gantry_manual_control
uint8 arm_mode
# dummy_link 车体系，vx、vy 单位 m/s，wz 单位 rad/s。
geometry_msgs/TwistStamped chassis_twist
geometry_msgs/TwistStamped arm_twist
float64 gimbal_yaw_rate
float64 gantry_vx_ratio
float64 gantry_vy_ratio
uint64 sequence
uint64 swerve_epoch
uint64 gimbal_epoch
uint64 arm_epoch
uint64 gantry_epoch
