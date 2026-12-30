# Each control tick, clocks in microseconds. Torque fields are motor Nm.
uint64 timestamp
uint32 interval_us
uint32 work_us
uint32 peak_work_us
uint32 late_ticks
uint32 attitude_age_us
uint32 rate_age_us
uint32 inhibits
uint32 saturation_ms
float32 lean
float32 roll
float32 pitch_rate
float32 right_speed
float32 left_speed
float32 proportional
float32 derivative
float32 velocity
float32 turn
float32 reaction
float32 right_request
float32 left_request
float32 right_sent
float32 left_sent
float32 speed_sp
float32 yaw_sp
float32 payload_kg
float32 confidence
float32 cg_velocity
uint8 phase
uint8 warnings
uint8 fault
uint8 valid

# Command journal. Bits 0/1 right/left. A successful write means queued
# to the OS only. NaN means no accepted command on that axis this tick.
uint32 sequence
uint32 tx_errors
uint32 right_encoder_age_us
uint32 left_encoder_age_us
float32 right_queued
float32 left_queued
float32 yaw_rate
float32 cg_applied
float32 trim
float32 torque_limit
float32 torque_slew
float32 test_value
uint8 command_mode # 1 Nm, 2 turns/s
uint8 write_mask
uint8 failed_mask
uint8 idle_mask
uint8 test_motor # 0 disabled, 1 right, 2 left
uint8 test_phase # 0 waiting, 1 entering, 2 running, 3 stopped
uint8 test_stop
uint8 ORB_QUEUE_LENGTH = 8

# Supervised identification. Separate from payload reaction compensation.
float32 capture_nm  # signed common demand before mixer limits, per motor
uint16 capture_ms  # elapsed since start of baseline
uint8 capture_phase  # 0 waiting, 1 ready, 2 baseline, 3 fit, 4 quiet, 5 check, 6 settling, 7 complete, 8 cancelled
