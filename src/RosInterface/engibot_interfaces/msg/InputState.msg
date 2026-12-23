std_msgs/Header header

# ET08 开关档位编码（与 ET08A/SBUS 解码一致）：
# 1=MIN/UP(raw 353)、2=MAX/DOWN(raw 1694)、3=CENTER/MID(raw 1024)、0=无法识别/离线。
# SA/SD 为两档开关（1/2 有效；接收机失联/未连接时输出中位 1024 -> 3，输入节点判离线）。
# SC 三档机构模式：1=底盘（Swerve）、2=Arm、3=Gantry。
# SB 三档（SC=2 时选 Arm 模式）：1=Hold、2=JointFollow、3=Gravity；SC=1/3 忽略。
# SA 两档（摇杆去向，SC=1 忽略）：1=两摇杆给底盘、2=两摇杆不给底盘（按 SC 空闲/右杆给龙门）。
uint8 SWITCH_LOW=1
uint8 SWITCH_HIGH=2
uint8 SWITCH_CENTER=3

# 输入节点统一信封：stream_session 在节点重启/设备流重建时变化，
# packet_sequence 在同一 stream_session 内严格递增，disconnect_seq 记录按键/离线边沿。
string source
bool is_online
uint64 stream_session
uint64 packet_sequence
uint64 disconnect_seq

# Gamepad 使用 buttons/triggers/四轴；ET08 使用四轴/SA..SD；未用字段为 0。
# Gamepad 的 sa/sb/sc/sd 字段保持 0；Manager 按 buttons 上升沿锁存虚拟 SC/SA/SB：
# SC=1 底盘/2 Arm/3 Gantry，SA=1 两摇杆给底盘/2 不给底盘，SB=1 Hold/2 JointFollow/3 Gravity；
# A 仍为回中申请使能，B 仍为撤销/失能；具体按钮表与共用场景表见 input_mapping.cpp。
uint16 buttons
uint8 left_trigger
uint8 right_trigger
int16 left_stick_x
int16 left_stick_y
int16 right_stick_x
int16 right_stick_y
uint8 sa
uint8 sb
uint8 sc
uint8 sd
