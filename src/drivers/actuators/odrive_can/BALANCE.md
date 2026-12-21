# Ron upright wheel control

Experimental Pixhawk 4 application for the PX4 FMU-v5. This build assumes
two independent wheel axes running the legacy ODrive 0.5.6 CANSimple protocol
on classic CAN1 at 1 Mbit/s. The motor controllers, gearing, wheel polarity,
mass distribution, estimator latency and control gains require bench validation.
This code has no hardware qualification. Never rely on the robot staying upright
after loss of torque. Use a mechanical restraint and independent power cutoff.

## Build and offline checks

Run from the PX4 root with PX4's NuttX build dependencies and a recent stable
Rust compiler supporting edition 2024. The host tests require g++ and GoogleTest.
Set GTEST_ROOT to the prefix containing include and lib if installed privately.

```sh
rustup target add thumbv7em-none-eabihf
src/drivers/actuators/odrive_can/test-balance.sh
make -j4 px4_fmu-v5_balance
```

On Ron Core, source /opt/px4/.venv/bin/activate and ~/.cargo/env first.
The local GTEST_ROOT is /opt/px4/odrive-test/gtest/usr.
The resulting build/px4_fmu-v5_balance/px4_fmu-v5_balance.px4 has board ID 50.
A shallow checkout may show v0.0.0. Verify the embedded Git revision and
target before deployment. No build or test command uploads firmware.

## Architecture

The dedicated balance build shares the ODrive NuttX configuration. Its CAN
driver owns both axes in one scheduled PX4 work item. There is no dependency
on a Jetson control loop. The normal ODrive rover build retains its mixer.
On the balance target the PX4 output mixer and actuator-test requests have
no authority over ODrive. Other PX4 output devices must be isolated separately.

Balance.cpp samples estimator attitude, body rates and raw encoder feedback.
The requested interval is 4 ms. The driver publishes ordinary feedback at
50 Hz. The interval and scheduling jitter still need measurement under load.
The Rust object uses no standard library or allocator. It implements local
state feedback with no position integral. Wheel drift remains possible.

* PX4 FRD axes, lean = negative pitch, lean rate = negative body Y rate near
  upright. Positive yaw turns right. Align and calibrate the IMU first.
* Both encoder speeds are multiplied by their individual forward signs.
  Speed is their mean in motor turns/s. Use equally geared axes.
* Common torque = KP × (lean − trim) + KD × lean rate + KV × (speed − target).
  The speed term moves the wheels under the body to create a corrective lean.
  Its sign assumes an inverted pendulum and forward-positive wheel coordinates.
* Turn torque = KY × (target yaw rate − measured body Z rate).
  The mixer first limits common torque to what both wheels can deliver under
  torque and slew constraints. Remaining differential authority produces
  right = common − turn and left = common + turn. The same direction signs
  convert to motor coordinates. Commands are motor Nm.
* An optional local ron_balance_setpoint carries speed_turns_s and yaw_rate.
  A missing, pre-arm or older than 100 ms request yields zero references.
  There is no MAVLink bridge or RC mapping for these fields yet. Maintain
  zero references during entry. No request is needed for stationary balance.
  This is a single trusted on-board reference, with no external arbitration.

## Inhibits and measurement plan

Keep motor power isolated for configuration and inspection. Both ODRV_ENABLE
(rover startup) and ODRV_BAL_EN (control permission) default off. Parameters
are read while disarmed. Do not rely on parameter edits as an emergency stop.
A matching rover airframe must start rc.rover. Use odrive_can status to see
driver state, faults, peak tick interval, encoder ages and the last applied
commands. Check vehicle_attitude and vehicle_angular_velocity with listener.

| Setting | Meaning |
| --- | --- |
| ODRV_NODE_R, ODRV_NODE_L | Distinct verified node IDs 0–62, right first |
| ODRV_CTRL_MODE | Balance requires torque mode (1) |
| ODRV_BAL_DIR_R, ODRV_BAL_DIR_L | Each +1 or −1, zero blocks output |
| ODRV_BAL_KP, KD, KV, KY | All use ODRV_BAL_ prefix. KP, KD, KV must be positive. KY may be zero |
| ODRV_BAL_TRIM | Equilibrium forward lean in radians, maximum magnitude 0.15 |
| ODRV_BAL_VMAX | Positive individual encoder speed trip in motor turns/s |
| ODRV_MAX_TRQ, ODRV_SLEW_TRQ | Positive per-motor limits in Nm and Nm/s |
| ODRV_WDOG_MS | Acknowledges a separately configured and verified watchdog on both drives, greater than ODRV_CMD_TMO and at most 500 ms |
| ODRV_HB_TMO, ODRV_FB_TMO | Heartbeat and encoder age limits in ms, with additional balance limits of 300 and 30 ms |

The driver cannot verify the physical watchdog, torque constant, current
limits, node wiring or onboard calibration. Check them independently.
With power to the motors isolated, verify the IMU signs, encoder signs by
hand where possible, axis health, startup state and sustained feedback rates.
Validate the physical model and tune in simulation before restrained testing.
The synthetic plant and gains in the Rust tests only check the control math.
Arm motion, arm feedforward and automatic stand-up are outside this controller.

The controller requires an observed disarm, fresh commander data, manual
mode, healthy idle axes and near-upright posture before requesting closed
loop. Both drives must report closed loop after the request. Entry limits
are 0.08 rad tilt error, 0.1 turns/s wheel speed and 0.25 rad/s pitch and
yaw rate. Active tilt error trips above 0.35 rad in pitch or roll. A tick
gap above 12 ms, stale attitude (>30 ms), stale angular rates (>16 ms),
stale encoder, estimator reset, kill, failsafe, invalid inputs or CAN
command failure inhibits control. A latched fault attempts zero and idle
until disarm. CAN loss can prevent delivery, making the drive watchdog
essential. No automatic resumption occurs after a latched fault.
