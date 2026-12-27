std_msgs/Header header

# engibot_vision 自瞄节点输出的发射头速度指令；engibot_manager 在已授权会话
# （authorization_generation > 0）且配置了 vision_aim_topic 时，用它覆盖
# /robot/control 的 shooter_mode / shooter_pitch_rate / shooter_yaw_rate / shooter_fire_mode。
uint8 FIRE_STOP=0
uint8 FIRE_PRIME=1
uint8 FIRE_SINGLE=2
uint8 FIRE_BURST=3

bool active
float64 pitch_rate
float64 yaw_rate
uint8 fire_mode
