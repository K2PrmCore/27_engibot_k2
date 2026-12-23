# Manager authorization stream for the four MIT lower controllers.
# Contains no motion, control mode or gamepad information.
# session is the positive Manager session; sequence increases per tick.
# An epoch of 0 revokes that channel; nonzero epochs are exact uint64 values
# in [1, 2^53-1] assigned independently per channel.
uint64 session
uint64 sequence
uint64 swerve_epoch
uint64 gimbal_epoch
uint64 arm_epoch
uint64 gantry_epoch
