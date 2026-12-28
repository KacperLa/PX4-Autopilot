# Ron upright wheel control

Experimental Pixhawk 4 application for the PX4 FMU-v5. This build assumes
two independent wheel axes running the legacy ODrive 0.5.6 CANSimple protocol
on classic CAN1 at 1 Mbit/s. The motor controllers, gearing, wheel polarity,
mass distribution, estimator latency and control gains require bench validation.
This code has no hardware qualification. Never rely on the robot staying upright
after loss of torque. Use a mechanical restraint and independent power cutoff.

See [Commissioning](COMMISSIONING.md) for shadow mode, real-time tracing,
profiles, fault capture, extra guards and RCG3.

## Build and offline checks

Run from the PX4 root with PX4's NuttX build dependencies and a recent stable
Rust compiler supporting edition 2024. The host tests require g++ and GoogleTest.
Set GTEST_ROOT to the prefix containing include and lib if installed privately.

```sh
rustup target add thumbv7em-none-eabihf
src/drivers/actuators/odrive_can/test-balance.sh
make -j4 px4_fmu-v5_ron
```

On Ron Core, source /opt/px4/.venv/bin/activate and ~/.cargo/env first.
The local GTEST_ROOT is /opt/px4/odrive-test/gtest/usr.
The resulting build/px4_fmu-v5_ron/px4_fmu-v5_ron.px4 has board ID 50.
A shallow checkout may show v0.0.0. Verify the embedded Git revision and
target before deployment. No build or test command uploads firmware.

## Architecture

Ron uses a single application for simulation, shadow and physical operation.
See [Unified sessions](UNIFIED.md) for the input and output boundaries.
The driver owns both CAN axes. PX4 ActuatorTest operates only in a disarmed
velocity bench session. Isolate other PX4 output devices separately.

Controller.cpp samples estimator attitude, body rates and raw encoder feedback.
The requested interval is 4 ms. The driver publishes ordinary feedback at
50 Hz. The interval and scheduling jitter still need measurement under load.
The Rust object uses no standard library or allocator. It implements local
state feedback with no position integral. Wheel drift remains possible.

* PX4 FRD axes, lean = negative pitch, lean rate = negative body Y rate near
  upright. Positive yaw turns right. Align and calibrate the IMU first.
* Both encoder speeds are multiplied by their individual forward signs.
  Speed is their mean in motor turns/s. Use equally geared axes.
* Common torque = KP × (lean − trim − applied CG offset) + KD × lean rate + KV × (speed − target).
  The speed term moves the wheels under the body to create a corrective lean.
  Its sign assumes an inverted pendulum and forward-positive wheel coordinates.
* Turn torque = KY × (target yaw rate − measured body Z rate).
  The mixer first limits common torque to what both wheels can deliver under
  torque and slew constraints. Remaining differential authority produces
  right = common − turn and left = common + turn. The same direction signs
  convert to motor coordinates. Commands are motor Nm.
* Only PX4 manual_control_setpoint steers Ron. Center pitch and yaw within 2%
  after session entry, source changes or input loss. Samples expire after 100 ms.
  Positive pitch requests forward speed (half the wheel trip, capped at 10 turns/s
  at full input). Positive yaw requests a right turn (2 rad/s at full input).
  Missing input zeros both references. Commander retains its own loss checks.

## Inhibits and measurement plan

Disconnect motor power for offline setup and inspection. For live shadow and recovery follow the shared-power precautions in UNIFIED.md. Select the driver session explicitly. ODRV_BAL_EN defaults off. Parameters
are read while disarmed. Do not rely on parameter edits as an emergency stop.
Use odrive_can status to see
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
Arm actuation, dynamic reaction torque prediction and automatic stand-up are outside this controller.

The controller requires an observed disarm, fresh commander data, manual
mode, healthy idle axes and near-upright posture before requesting closed
loop. Both drives must report closed loop after the request. Entry limits
are 0.08 rad tilt error, 0.1 turns/s wheel speed and 0.25 rad/s pitch and
yaw rate. The active cutoff defaults to 0.30 rad. Absolute pitch, trim-relative pitch and roll are tested independently. A tick
gap above 12 ms, stale attitude (>30 ms), stale angular rates (>16 ms),
stale encoder, estimator reset, kill, failsafe, invalid inputs or CAN
command failure inhibits control. A latched fault attempts zero and idle
until disarm. CAN loss can prevent delivery, making the drive watchdog
essential. No automatic resumption occurs after a latched fault.

## Commissioning and tuning without rebuilding

The tilt limit ODRV_BAL_TILT spans 0.10–0.35 rad. Neither trim nor arm
compensation moves the absolute limit. ODRV_BAL_RATE defaults to 4 rad/s
for pitch and roll (0.5–5), with an independent 6 rad/s yaw cutoff.
Require ODRV_BAL_DWELL (500 ms by default, 250–2000) of continuous quiet,
healthy, disarmed manual-mode readings before arming. A fault requests
zero torque and IDLE on both drives. The robot can fall at that point.
Keep a restraint in place. The watchdog and emergency stop must function
even if the controller or the CAN bus fails.

1. Keep torque inhibited. Record the starting parameter export and firmware
   commit. Validate measured axis directions, limits, estimator alignment,
   actual watchdog expiry and bus timing independently. The running driver
   sends idle commands even while disarmed. Give it exclusive bus ownership.
2. With the ODrive driver running, use MAVLink 2 on dedicated TELEM1.
   Check MAV_PROTO_VER (2 forces v2), system ID (RON_SYSID defaults to 1)
   and autopilot component 1. Check actual baud, stream bandwidth and
   companion UART path before use. Only one process may own that UART.
   The companion waits for status, so a v1-only link will stall.
   Component IDs and echoes do not authenticate senders. Use a trusted
   direct link and prevent forwarding from untrusted peers.
3. Build the Linux client and run the offline checks from the repository root
   with the PX4 Python environment and Rust active.

   ```sh
   cd Tools/ron-link
   cargo build --locked
   cargo test --locked
   python3 test_loopback.py -v
   ```

4. Set LINK to the verified serial connection string, for example
   `serial:/dev/ttyTHS3:921600` on Ron Core.
   Run `target/debug/ron-link "$LINK" monitor > trial.csv`. Save the flight
   log too. The requested 10 Hz serial stream undersamples a 250 Hz loop.
   Inspect peak interval and use high-rate instrumentation before drawing
   conclusions about stability or oscillations.
5. Stop the monitor. While disarmed, use
   `target/debug/ron-link "$LINK" set ODRV_BAL_KP "$VALUE"` with a gain
   derived from the measured plant. Repeat for KD, KV, KY, TRIM, TILT,
   RATE or ODRV_CG_MAX and ODRV_CG_SLEW. Use full parameter names.
   The client checks disarmed heartbeat and driver state and waits for
   matching PARAM_VALUE. A timeout leaves the write uncertain. Read back
   before proceeding. Verify persistence after reboot. PX4 may accept
   writes from other clients during operation. The controller refreshes
   its cached settings only when disarmed. Set modes, directions and
   enable switches separately through normal PX4 parameter management.
6. Establish stable restrained fixed-arm behavior first. Test sensor loss,
   stale commands, excessive tilt, CAN interruption and disarm under
   restraint before permitting motion. Change one gain per trial and compare
   settling, wheel travel, commanded torque, saturation and fault history.
   No known-safe gains are provided. Do not tune on an unsupported robot.

## Arm compensation over MAVLink 2

ODRV_CG_MODE defaults to 0 (off). Start with 1 (preview) and keep
ODRV_BAL_EN off. Set a positive ODRV_CG_MAX in radians, at most 0.1.
The default zero deliberately blocks modes 1 and 2. Preview reports target
with zero applied correction. Check sign and magnitude against static
measurements for every relevant pose and load. Mode 2 (apply) accepts
only post-activation status echoes. Start the apply client once active.
Use `target/debug/ron-link "$LINK" preview` or replace preview with apply.
Both read fresh lines from standard input and emit CSV on standard output.

Supply either two numbers (equivalent forward shift and CG height, meters)
or a line starting with "links " followed by semicolon-separated groups
of five numbers per rigid body. Each group gives mass in kg, neutral X,
neutral Z, current X, current Z. Include fixed body, arms and payload.
Use each center of mass relative to the axle in an upright body frame,
X forward and Z **up**. Example for offline codec tests only:

    links 3 0 0.5 0 0.5;1 0 0.5 0.25 0.5

The client calculates mass-weighted neutral and current CG vectors, then
encodes current height times the tangent of their forward angle difference.
PX4 requests minus atan2(shift, height), so a forward shift asks for a
backward lean. This quasi-static model assumes a calibrated neutral trim.
RCG3 can add externally modeled reaction torque. No inertial model is inferred here. Joint kinematics, physical
link masses, load estimation and an arm-motion interlock remain external.
Do not stream recorded or stale inputs. The client measures time from line
receipt, not sensor acquisition. Supply current estimates only and stop
the upstream arm trajectory on stale joint data or loss of confirmation.

Each response uses the latest input received within 120 ms. PX4 checks
a recently issued, strictly increasing status timestamp. ODRV_CG_TMO
defaults to 250 ms (100–400) from that timestamp. When it expires, the
target returns to zero. ODRV_CG_SLEW limits both application and decay
to 0.10 rad/s by default (0.01–0.50). A shifted load can still destabilize
Ron after expiry. Verify loss of link under restraint at each load.

Wire format uses TUNNEL type 0 and little-endian IEEE 754 floats.
RBS1 from component 1 to 191 uses <4sQQIIBBBB10f> in CSV column order
after the tag. RCG1 in reverse uses <4sQff> with status timestamp in
microseconds, equivalent forward shift and height. Both share the PX4
system ID. The receiver accepts this channel only on TELEM1.
Status states 0–3 mean disarmed, waiting for both axes, active and fault.
New codes 8 and 9 cover base divergence and sustained common torque saturation.
Fault codes 1–7 cover commander, configuration, feedback/timing, attitude,
control envelope, startup qualification and drive/CAN failures respectively.
Flag bits 1, 2, 4, 8 and 16 indicate feedback and quaternion validity,
fresh estimate, balance enabled, qualified dwell and torque at limit.
Velocities are raw motor turns/s and torque columns are commanded motor Nm.
Use the accepted echo and applied angle to confirm receipt and response.

## ODrive diagnostics and recovery

Run from Tools/ron-link, with exclusive UART access. Follow the shared-power precautions in UNIFIED.md and capture a timestamped
session with both drives idle.

```sh
target/debug/ron-link "$LINK" diagnostics | tee "drives-$(date +%Y%m%d-%H%M%S).csv"
```

Each row identifies one wheel and CAN node. PX4 alternates right and left
with trace data sharing the serial budget. Rates can fall under load. Times are microseconds since PX4
boot. Age fields use milliseconds. NA means missing, stale or unsupported.
If rows stop, the connection is unknown. Do not assume a healthy drive.
State 1 is idle and 8 is closed loop. Flags identify the affected subsystem
from the heartbeat. Bit masks include their raw hex values and names for
legacy ODrive 0.5.6. Controller flag bit 7 means trajectory complete.
Temperature readings are unavailable over this CAN protocol, although
overtemperature errors are decoded. Voltage and current columns are reserved and marked unavailable.
Use the power module battery status for pack voltage and current.

Heartbeat and cyclic CAN reports are received while balancing. Configure
cyclic motor, encoder and controller errors on the drives for detailed live
coverage. Fresh detail expires after 600 ms.
Additional polling only runs disarmed with two fresh idle axes. Any CAN
request can feed this firmware's watchdog. Test watchdog expiry independently.
RX counts matching CAN frames, TX counts successful writes, RX errors cover
read and malformed-frame failures, and TX errors cover write failures.
These counters do not measure physical bus error rates or prove delivery.

PX4 keeps the last driver trip and most recent heartbeat incident per wheel,
including a counter, original flags, time and accumulated detail masks.
UNRESOLVED means the flagged subsystem has no captured nonzero detail.
History survives an error clear, but restarting the driver or remapping
nodes can discard it. Archive the CSV and PX4 ULog ron_drive_status topic.
Reports are sampled and can skip intermediate changes. There is no permanent
onboard fault journal. A fault in any heartbeat in a CAN batch inhibits
control even if followed immediately by a clean heartbeat.

### Explicit clear

Save diagnostics first. On Ron the powered ODrive also supplies the motors.
Restrain the chassis with both wheels suspended and clear, keep the
cutoff accessible and verify both axes are stationary. Resolve the cause
and check that no other axes share the controller. For idle watchdog
expiry, verify both healthy idle heartbeats after clearing. The watchdog
can expire again during the handover to shadow. Shadow polls the healthy
idle pair and cannot clear an existing fault. A successful clear does not qualify the robot for motion. Legacy
ClearErrors affects the entire ODrive, including other axes on that board.
Disarm PX4, set ODRV_BAL_EN to zero and verify both nodes are idle.
Stop the diagnostic reader before issuing this command.

```sh
target/debug/ron-link "$LINK" clear-errors --both-idle
```

Only use on a trusted isolated link. The tool requires a recent disarmed
heartbeat. PX4 independently checks commander state, inhibits, two fresh
idle heartbeats, an existing error, matching nodes and the latest report
timestamp. On the unified build, use the dedicated recovery session in UNIFIED.md.
Recovery issues a single board-wide write without automatic retries.
Result 1 means submitted, 2 means both idle heartbeats subsequently read
healthy, 3 refused, 4 write failure and 5 unconfirmed. A timeout or partial
write leaves the state uncertain. Verify both drives before any further
action. Healthy heartbeats do not prove the underlying cause was repaired.
No clear request enables balance, arms PX4 or resets the recorded history.

ROD1 is a 120-byte little-endian MAVLink 2 TUNNEL payload alongside RBS1.
See BalanceWire.hpp and Tools/ron-link/src/drive.rs. RCL1 uses <4sQBB>
with the report timestamp and right/left node IDs. Source and target IDs
follow the same rules as RCG1. IDs do not authenticate commands.
Protocol reference [ODrive 0.5.6 CANSimple](https://github.com/odriverobotics/ODrive/blob/fw-v0.5.6/Firmware/communication/can/can_simple.cpp).

## Wheel odometry

The read-only Rust estimator runs after control in the CAN feedback path.
ODRV_OD_RADIUS defaults to 0.0885 m and ODRV_OD_TRACK to 0.235 m. Zero
disables estimation. Assumes one encoder revolution per wheel revolution
and uses the balance direction signs. Forward lean adds to relative
wheel travel. Attitude yaw increments rotate each arc into the local
forward/left frame. The independent differential wheel yaw is diagnostic.

ron_odometry is local to the driver session. Ignore invalid or stale data
and start a new alignment when segment_start changes or PX4 restarts.
The first matched pair seeds the origin. Loss of feedback, attitude resets
and implausible encoder jumps break continuity. Check timestamp_sample
against PX4 boot time even when publication stops. Encoder times are CAN
receipt times. The yaw residual is not calibrated uncertainty. This topic
is logged locally and has no authority over torque or navigation.
