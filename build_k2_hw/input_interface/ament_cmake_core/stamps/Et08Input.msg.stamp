std_msgs/Header header

# Legacy field names kept for ROS compatibility. Raw ET08 SBUS stick counts:
# rocker_r = right_stick_x, rocker_r1 = right_stick_y,
# rocker_l = left_stick_x, rocker_l1 = left_stick_y.
int16 rocker_r
int16 rocker_r1
int16 rocker_l
int16 rocker_l1
uint8 sa
uint8 sb
uint8 sc
uint8 sd
bool is_online

# Additive source state (old endpoints without these fields are incompatible):
# receiver_session is nonzero and changes on node start and device reset/reopen;
# disable_seq increments once on each usable -> disabled/offline edge.
uint64 receiver_session
uint64 disable_seq
