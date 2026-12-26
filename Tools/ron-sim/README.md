# Ron simulation on Jetson

The local and check modes use Rust on the Jetson. Neither opens a serial device.
Use the explicit simulation session on the unified px4_fmu-v5_ron image.
The MAVLink receiver on TELEM1 passes observations to the shared balance
controller, torque mixer and guard. The driver does not open physical CAN in
simulation. Keep real motor power isolated throughout. The Pixhawk stays
disarmed. Do not
connect physical actuators to other outputs. This is a controller HIL test.
It does not validate the production scheduling, EKF, arming logic, CAN driver,
ODrive electrical behavior or transport fault handling.

## Reproduce on Ron Core

Run from this directory in the PX4 checkout on the Jetson. The companion uses
MuJoCo 4.2.0, a C compiler, Rust 2024 and the free-base Ron model. Three.js
0.160.1 is served locally from the extracted npm package at
`/opt/px4/ron-sim-cache/package/build/three.module.min.js` (sha256
`3e690ac7d180b0aadf0891bea39eec643e29e2d3e75c99b18689518665f69ba6`).

```sh
source ~/.cargo/env
export MUJOCO_DIR=/opt/px4/ron-sim-venv/lib/python3.12/site-packages/mujoco
export RON_MODEL=/opt/px4/ronTheHelper/test/system/assets/humanoid_freebase.xml
cargo test --locked --release
cargo run --locked --release -- check
target/release/ron-sim local
```

Use one server at a time. The live server is bound to localhost. On the laptop,
use `ssh -NT -L 127.0.0.1:8876:127.0.0.1:8876 ron-core@192.168.1.247`
and open http://127.0.0.1:8876/. The viewer is read-only. A paused indicator
means recent state has stopped arriving. The pose feed is approximately 42 Hz.
The browser draws independently and the chart shows raw motor signs.

## Moving the control calculation to the Pixhawk

Build `make px4_fmu-v5_ron` at the repository root in the PX4 build environment.
Verify the compiled module boundaries with test-module-boundaries.sh and confirm the
package matches board 50. Use the Ron UART skill for an explicitly authorized
upload. Keep the original application package and parameters for restoration.
The application speed is 2000000 baud, separate from the bootloader at 115200.
Set `RON_HIL_BAUD=921600` for the previous setting or `1500000` for an
intermediate test. The client rate must match SER_TEL1_BAUD. Changing
the environment alone never changes the controller configuration.
The CPU report uses process CPU time as a percentage of one Jetson core.
Divide px4_permille_sum by px4_samples and then by ten for mean Pixhawk
CPU percent. Zero samples means the value is unavailable.
Verify the installed build, stop any other UART client and local-mode server,
then run `target/release/ron-sim hil` from this directory. The simulator never
flashes, arms, starts drives, changes parameters or falls back to local control.

The Jetson sends a MAVLink 2 TUNNEL from 254/191 to 1/1 every 4 ms. The
little-endian RHI1 request carries a sequence, lean, rates, signed wheel speeds,
CG offset, speed and yaw references, and an inhibit. A 40-byte RHO1 reply
echoes the sequence, torques, trip, warnings and four control terms.
Sequence zero begins an episode. A trip latches zero until the next episode.
The plant holds the previous torque between replies. Missing, malformed or
out-of-order replies stop a run. After each completed episode inspect
`target/hil-0.csv` through `target/hil-5.csv` before the next cycle overwrites them.
rx_us measures round trip on the Jetson. apply_ms is the first simulation step
that consumed the reply, with the episode end as a sentinel for trailing replies.
The standard flight logger is separate from this simulation protocol.

## Measuring UART timing

The dedicated receiver sleeps in a serial read until bytes arrive. Its 20 ms
idle timeout never blocks physics. Writes use a separate handle with zero
timeout. The simulator stops if more than three requests are outstanding.
A single reply above 4 ms is a timing miss and may still be consumed.

- `send_lag_us` measures lateness relative to the scheduled sample start.
- `write_us` covers packet preparation and submission to the serial driver.
  Return from write does not indicate that the bytes have left the UART.
- `rx_us` includes that write and ends at matching reply decode. Add
  `send_lag_us` to measure from the scheduled start.
- `background_id` and `background_gap_us` identify the most recent decoded
  non-TUNNEL MAVLink message and its age at reply decode (-1 if absent).
  Close timestamps can reflect buffering or scheduling on either end.
- For consumed replies, subtract `4 * seq` from `apply_ms` to find the
  simulation delay in milliseconds. Exclude the episode-end sentinel.

Keep comparisons at identical scenario and stream settings. Record timing
misses separately from lost replies and physics overruns. These measurements
cover the simulation transport and cannot certify physical motor timing.

### Optional board-side timing

With the timing-enabled unified image already in simulation mode, run
`RON_HIL_TIMING=1 target/release/ron-sim hil` instead of the normal HIL
command. This adds a version byte to the sample and requests a 20-byte
little-endian trailer. Legacy operation is the default. A mismatched reply
length is ignored and missing responses stop the simulation.

- `px4_received_us32` is the low 32 bits of the PX4 clock at handler entry.
  Compare successive timestamps modulo 2^32. Jetson and PX4 clocks have
  unrelated origins. Do not subtract one clock directly from the other.
- `px4_step_us` is the controller call, included in `px4_handler_us`, which
  covers the handler up to trailer preparation.
- `px4_queued_bytes` samples the NuttX transmit queue before sending. This
  excludes hardware FIFO contents and can change before the write.
- `px4_prev_send_us` is the **previous** sequential reply's MAVLink send
  call, including lock acquisition. Shift it back one row within each file.
  The last send is unavailable. Missing fields use -1.

Compare to ordinary runs because extra bytes change wire time. A fast send
call cannot rule out queueing after the call or delays before handler entry.

## Limits

The fixture approximates Ron with primitive geometry. Physics uses 1 ms steps,
implicitfast integration and frictional wheel contact. Torques are ideal joint
inputs with mirrored left-axis sign. Unified HIL reads the same PX4 balance tuning as hardware at session start.
Restart the disarmed simulation session after parameter changes. Zero gains
or limits can trip the simulation. Local checks use fixed fixtures and cannot validate live PX4 parameters.
The CG comparison uses simulated ground truth. Feedback loss injects a stop
flag, not a real dropped CAN frame. The tip test injects an external pitch
torque. Validate masses, inertia, gearing, friction, motor limits, sensor noise,
delays and fault behavior before relying on results for the physical robot.

## Repeatable HIL latency checks

Use the unified FMUv5 Ron image. With Ron supported, motor power isolated,
and the Pixhawk disarmed, confirm simulation mode before running the client.
The simulator requires exclusive access to the UART and viewer port. Keep
the same physics model, 250 Hz sample rate and 1 ms integration steps
across runs. The simulator never selects the Pixhawk session.

Run from this directory with RON_MODEL and MUJOCO_DIR set as above.

```sh
cargo test --locked --release
cargo build --locked --release
target/release/ron-sim check
target/release/ron-sim hil-bench 2
```

Each cycle covers the six scenarios (10,204 replies). The benchmark stops
on protocol or scenario failure and returns nonzero when its timing budget
is exceeded. It reports nanoseconds using nearest-rank percentiles over
all cycles. The HIL benchmark requires median round trip below 2 ms, p99.9 at most
4 ms and at most one late sample per thousand overall for each 4 ms metric.
Two consecutive late scheduled replies within an episode fail the run.
The maximum scheduled latency is 8 ms. Simulated torque updates may be at
most 12 ms apart, including episode edges. Replies superseded at the same
physics step count as one update. The original zero-miss verdict with p99.9
below 3 ms remains visible as strict_pass. These experimental criteria apply
only to the HIL benchmark. Physical deadlines are unchanged.
Sequence validation and the normal
outstanding-request limit stay active. For a million-sample trial use 99
cycles (1,010,196 samples, approximately 67 minutes). Keep the log, since
the six CSV files roll over. A short pass does not establish long-run timing.

### Independent experiments

Change one setting per comparison. Repeat baseline runs between variants.

* Set RON_HIL_NICE=-10 to request higher normal scheduling priority on
  physics and receive threads only. The allowed range is -10 through 0.
  This requires an appropriate nice limit (for example LimitNICE=-10 in a
  system service running as ron-core). Leave the variable unset to inherit
  the launcher's default. Avoid running the simulator as root.
* RON_HIL_CPUS=5,4 binds physics to CPU 5 and the reader to CPU 4. Both
  CPUs must be in the process's allowed set. It does not reserve the cores
  against other tasks. Neither option changes the viewer threads.
* On firmware with the quiet profile, RON_HIL_QUIET=1 sends RHQ1 instead
  of RHI1 without increasing packet size. Only accepted simulation requests
  on TELEM1 suppress periodic ATTITUDE, ATTITUDE_QUATERNION, LOCAL_POSITION_NED,
  GLOBAL_POSITION_INT, VFR_HUD and VIBRATION. Stream parameters are untouched.
  Normal service resumes after session invalidation or after 100 ms without
  a refresh as observed by the sender. Older firmware ignores RHQ1.
* With the new firmware, use the PX4 shell command
  `odrive_can start sim fast-dma` in place of `odrive_can start sim` from
  a stopped session. Check `odrive_can status`. The optional interval is
  500 us instead of 1000 us. It affects the shared board RX DMA timer
  during this session, so monitor CPU usage and other serial traffic too.
  Revocation or stopping the module restores the original period. Stop
  the simulator first, then `odrive_can stop` before selecting another session.
* Keep RON_HIL_TIMING unset for budget checks. The diagnostic trailer adds
  wire time. Use it separately to investigate queue depth and handler delay.

The faster DMA and quiet options need a firmware update from 5556d96622.
The Jetson scheduling options and benchmark work with that revision.

## Virtual ODrive regression and exploratory cases

With the model and MuJoCo environment above, run `cargo run --locked --release -- suite fault-right`
for one offline case or omit the case name for all cases. See CASES in
src/scenarios.rs. The full suite returns failure for unmet expectations,
including the two known jam advisory misses. Keep those visible.
A physical fall after torque cutoff is expected. Assertions check the first
trip step, both torque outputs and retained evidence through healthy feedback.
The four path cases check motion and stopping with simulation-specific speed
feed-forward. Circle and square also check intermediate waypoints.

The independent nominal MuJoCo state has its own controller, matching command
trajectory and nominal arm compensation. It has no injected disturbances.
Yaw-rate deviation is a comparison metric only. A joint brake models a seized
wheel. A horizontal spring and damper constrain a trapped wheel center while
allowing wheel rotation. Neither implies an ODrive error. The experimental
advisory flags sustained unexpected pivots during near-straight commands
and separately flags yaw/encoder disagreement. It never controls torque.

The optional hil-suite transport requires the new unified firmware and an
explicit disarmed simulation session with motor power isolated. It uses
lockstep simulation time and reports late steps. It does not establish
real-time performance. The current installed firmware predates this protocol.
RVC1 carries the simulation sample and four fixed eight-byte CANSimple frames
with little-endian IDs, ordered by right then left, heartbeat then encoder.
ID 65535 marks a missing frame. RVO1 appends two cause masks and two raw
axis errors, right first. Mask bits 0 through 4 indicate drive error, missing
heartbeat, missing encoder, closed-loop exit and invalid data. Sequence zero
begins an independent simulated episode. Do not use this to recover hardware.

Both transports use the same C++ virtual adapter, CANSimple decoding,
DriveDetail heartbeat processing, feedback age helper and Rust controller.
The simulation latch is independent of the hardware driver's state machine.
The host driver harness separately tests actual drive and zero/idle methods
against failed CAN writes. Neither proves physical delivery or idle.

## Standalone PX4 node

Set `RON_PX4_SOCKET` to the private Unix stream socket of the Ron CTL
ron-px4 HIL process before starting `hil` or `hil-suite`. The node owns
the serial connection and publishes telemetry and trigger maps for the
recorder. When the variable is set, connection failure stops the client.
No serial fallback is attempted. The timed and quiet profiling extensions
remain direct-only. Unset the variable only for legacy direct use with
the standalone node stopped. Never run both UART clients together.

## Local odometry regression

Run the offline suite separately for ramp, reverse, circle and square. The
host harness captures the same Rust estimate and message field mapping used
by the driver, before uORB transport. It uses decoded virtual encoder turns,
simulated pitch and integrated body gyro. Only the scorer reads reference
XY and heading. Each 4 ms sample after initialization must be valid with
position error under 5 cm and heading error under 0.02 rad. These are
simulation regression limits. They do not bound real drift. Legacy HIL does not
yet transport odometry.

Use the matching freebase XML with 177 mm tires and 235 mm center spacing.
The torso capsule radius is a 65 mm approximation for floor clearance.
Simulated inertia, slip and IMU noise still need hardware validation.

### Pixhawk odometry comparison

With the unified image and a confirmed disarmed simulation session, start a
fresh ron-px4 hil bridge with a private socket and isolated CData registry.
Set RON_PX4_SOCKET to that socket and run the release binary with
`hil-odom ramp`, `hil-odom reverse`, `hil-odom circle` or `hil-odom square`.
Each invocation needs a new bridge. This opt-in path runs the estimate on
the Pixhawk. Legacy hil-suite keeps its original packet lengths.
RVC2 appends float32 integrated FRD gyro heading at byte 92. RVO2 adds
a 60 byte ROM1 record at byte 56. The controller receives no reference XY.
The timing counter measures lockstep iterations over 4 ms, without dropping
physics steps. Simulated clocks advance 4 ms per reply.

ROM1 is also sent separately on the balance telemetry stream in the physical
driver path. Little endian layout after magic is three u64 timestamps
(publication, sample, segment origin), seven f32 fields in RonOdometry.msg
order, then u32 validity. Physical data uses boot time, HIL uses episode
time. HIL never publishes simulated samples into the physical uORB topic.

## Ron Core navigation mode

`ron-sim core STEPS` runs only the MuJoCo plant and sensor model at 250 Hz.
It requires RON_MODEL and RON_PX4_SOCKET pointing to an isolated hil-core
bridge. It sends RCN2 packets with empty motion references and receives
RVO2 replies. Ground truth on stdout is step, forward X, left Y and yaw.
The original scripted scenarios remain available as controller fixtures.

`ron-sim virtual-px4` is the offline peer for the Ron the Helper pipeline
test. It reads and writes binary MAVLink on standard input and output using
the host build of the virtual drives, balance controller and odometry.
See rust/ron-core/README.md in Ron the Helper for the automated PTY run.
This path does not test board scheduling, serial hardware or physical drives.
