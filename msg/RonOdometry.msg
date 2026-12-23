# Local planar axle pose. Each segment starts at zero, +X forward, +Y left, positive yaw left.
uint64 timestamp
uint64 timestamp_sample # newest encoder receipt, PX4 monotonic us
uint64 segment_start # first sample after start or loss of continuity
float32 x_m
float32 y_m
float32 yaw_rad
float32 speed_m_s
float32 yaw_rate_rad_s
float32 wheel_yaw_delta_rad # independent wheel-only turn over the sample interval
float32 yaw_residual_rad # wheel delta minus attitude delta, not calibrated covariance
bool valid
