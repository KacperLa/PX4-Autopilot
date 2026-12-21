# Optional onboard reference. Timeout returns to zero speed and yaw rate.
uint64 timestamp       # PX4 monotonic time in microseconds
float32 speed_turns_s  # forward-positive mean motor encoder turns/s
float32 yaw_rate       # body FRD rad/s, positive right
