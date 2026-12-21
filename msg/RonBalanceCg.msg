# Arm-induced change in the whole sprung body's longitudinal CG vector.
uint64 timestamp     # PX4 receive time (us)
uint64 echo          # timestamp of the balance status used for this sample
float32 forward      # change in forward CG offset from trim posture (m)
float32 height       # current CG height above axle (m)
float32 cg_velocity # forward m/s
float32 reaction # signed common motor torque feedforward per wheel Nm
float32 payload_kg
float32 confidence
float32 speed # mean motor turns/s
float32 yaw # rad/s
