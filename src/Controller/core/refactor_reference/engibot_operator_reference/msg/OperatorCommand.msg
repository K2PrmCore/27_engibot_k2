uint8 MANUAL=0
uint8 FOLLOW=1
uint8 SPIN=2
uint8 LOCK=0
uint8 GRAVITY=1
uint8 TELEOP=2

# Both twists use the same stamp. The chassis input is relative to gimbal_yaw_link;
# the arm input is relative to base_link. Velocities are m/s and rad/s.
geometry_msgs/TwistStamped chassis
geometry_msgs/TwistStamped arm
uint64 arming_epoch
bool authorized
bool released
bool drive_selected
bool arm_selected
uint8 chassis_mode
uint8 arm_mode
float64 gimbal_yaw_rate
int8 effector_direction
