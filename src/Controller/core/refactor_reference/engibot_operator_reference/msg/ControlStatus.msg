uint8 DISARMED=0
uint8 UNCONFIGURED=1
uint8 FEEDBACK_FAULT=2
uint8 CONTROL_FAULT=3
uint8 ENABLE_REQUESTED=4

std_msgs/Header header
uint64 arming_epoch
# Effective requests observed in this update; CAN could still inhibit transmission.
uint8 chassis
uint8 gimbal
uint8 arm
uint8 effector
bool wheels_observed
bool imu_observed
