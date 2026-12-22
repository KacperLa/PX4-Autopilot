# Ron simulation on Jetson

The local and check modes use Rust on the Jetson. Neither opens a serial device.
Use hil with the dedicated px4_fmu-v5_ronhil image or with an explicitly
selected simulation session on the unified px4_fmu-v5_ron image. Its TELEM1 MAVLink
receiver runs the shared Rust state feedback, torque mixer, and guard once per
simulation request. Only the dedicated image omits the physical ODrive driver.
Keep real motor power isolated throughout. The Pixhawk stays disarmed. Do not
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

Build `make px4_fmu-v5_ronhil` at the repository root in the PX4 build environment.
Verify that the ELF has ron_hil_step and no odrive_can_main and that the
package matches board 50. Use the Ron UART skill for an explicitly authorized
upload. Keep the original application package and parameters for restoration.
The application speed is 921600 baud, separate from the bootloader at 115200.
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
inputs with mirrored left-axis sign. Gains in hil.rs are simulation-only.
The CG comparison uses simulated ground truth. Feedback loss injects a stop
flag, not a real dropped CAN frame. The tip test injects an external pitch
torque. Validate masses, inertia, gearing, friction, motor limits, sensor noise,
delays and fault behavior before relying on results for the physical robot.
