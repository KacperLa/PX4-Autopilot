# Physical CAN snapshot. Axis order is right, left. No IMU or goals.
uint64 timestamp
uint64 session
uint64[2] encoder_us
float32[2] turns
float32[2] turns_s
float32[2] position_velocity # Log only, raw axis turns/s over ~40 ms, NaN without fresh history
uint8 command_mode # 0 none, 1 torque, 2 velocity. Inactive setpoint fields are zero.
float32[2] applied_nm
float32[2] applied_turns_s
int32[2] direction
uint8 mode
uint8 state
uint8 fault
bool ready
bool both_idle
bool configured
