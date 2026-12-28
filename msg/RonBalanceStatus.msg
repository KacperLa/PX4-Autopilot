uint64 timestamp
uint64 accepted_echo
uint32 interval_us
uint32 rejected
float32 lean
float32 roll
float32 pitch_rate
float32 yaw_rate
float32 right_velocity
float32 left_velocity
float32 right_torque
float32 left_torque
float32 cg_target
float32 cg_applied
float32 trim
uint8 state           # 0 disarmed, 1 waiting, 2 active, 3 fault
uint8 fault           # see BALANCE.md
uint8 cg_mode         # 0 disabled, 1 preview, 2 applied when active
uint8 flags           # 1 feedback fresh, 2 CG fresh, 4 enabled, 8 qualified, 16 torque limited, 32 auto Hold enabled, 64 Hold, 128 axle anchored
