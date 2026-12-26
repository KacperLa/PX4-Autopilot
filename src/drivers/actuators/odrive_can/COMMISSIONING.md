# Ron balance commissioning

For the combined image see [UNIFIED.md](UNIFIED.md). Its session rules supersede the dedicated balance build instructions.

This is experimental firmware for the FMU-v5 balance build. Start with
[BALANCE.md](BALANCE.md) for setup, frame conventions and recovery.
All examples assume an isolated TELEM1 link. Run one client at a time
from Tools/ron-link. Keep the robot restrained and drive power isolated
during initial inspection. No example arms the robot.

## Who owns each fault

ODrive owns encoder integrity, motor and controller faults, electrical and
thermal protection and its drive watchdog. PX4 consumes the reported flags,
checks the age of required data and stops both wheels on lost authority.
A missing CAN message is a transport problem. It does not diagnose a broken
encoder. PX4 does not synthesize a second drive fault or run another
motor watchdog. It limits wheel speed to the robot operating envelope.

The Pixhawk must handle changing posture and loss of balance locally.
The Jetson can suggest bounded references and record telemetry. Disconnecting
the Jetson does not stop stationary balancing. Stop arm motion on loss of
acknowledgements. An extended arm can leave the body unbalanced after expiry.

## Commission without torque

1. Back up the full PX4 and ODrive configurations. Confirm node identities,
   axis orientation, firmware protocol, the independent energy cutoff and
   the configured ODrive watchdog. Reserve the CAN bus for this controller.
2. With PX4 disarmed, set ODRV_BAL_EN=0 and ODRV_BAL_SHDW=1. Set the validated
   wheel signs, speed envelope, torque cap, slew and model gains. Both
   enabled simultaneously inhibits control. The driver continues to request
   zero and IDLE. The shadow result cannot enter the drive command path.
3. With fresh IMU, gyro and wheel data run
   `target/debug/ron-link "$LINK" trace`. Expect phase shadow, valid=1,
   and both sent fields zero. Verify that a forward tilt requests forward
   physical torque after applying each direction sign. Tilt beyond the
   envelope invalidates the shadow calculation. A missing prerequisite
   must never be treated as a successful test.
4. If feedback is available without motor actuation, run
   `target/debug/ron-link "$LINK" direction right` and slowly rotate only the
   right wheel forward by hand. Repeat with left. The observer checks for
   three consecutive forward readings of at least 0.05 motor turns/s with
   the other axis quiet. Reverse motion or movement of the other wheel
   fails the test. Check node IDs, gearing and axis signs. This checks
   encoder orientation only. Verify actual motor polarity separately on a
   restrained bench using the drive's commissioning tools.
5. Verify the mapped PX4 kill input shows kill in blocked_by. The existing
   commander kill signal gates the controller and faults an active run.
   A software kill is separate from an independent hardware energy cutoff.
   Verify that cutoff physically with a qualified test setup before powered
   trials. Do not use a parameter write as an emergency stop.
6. Separately verify both drives' configured watchdogs with an appropriately
   restrained and instrumented fixture. Observe drive-reported expiry after
   loss of all addressed traffic. Ordinary messages, including IDLE and
   diagnostic reads, can refresh legacy watchdogs. Stopping the Jetson alone
   does not simulate loss of Pixhawk CAN. Verify partial communication
   failures too. No firmware check establishes the actual cutoff time.
7. End shadow mode while disarmed. Verify limits and gain readback again.
   Keep compensation and navigation authority at zero for the first
   restrained fixed-arm trial. Do not proceed to free balance on the
   basis of the synthetic simulation.

## Observe and tune

| Command after ron-link "$LINK" | Behavior |
| --- | --- |
| trace | RBT1 CSV with phase, startup inhibitors, timing, sensor ages, contributions, requests and commands |
| snapshot > trip.csv | Buffer the latest five seconds of received trace rows and exit on the first observed fault |
| save baseline.txt | Read nine tuning values from PX4 into a new file |
| compare baseline.txt | Show parameter differences |
| restore baseline.txt | Validate the complete profile, require balance disabled, write sequentially and check every response |

A profile includes KP, KD, KV, KY, trim, tilt, rate, CG max and CG slew.
It excludes enables, directions, torque authority and modes. Zero primary
gains are valid backup values and inhibit control. Restore is non-atomic.
If interrupted, leave the robot disarmed, inspect readback and compare.
A matching reply does not establish nonvolatile persistence.

The driver publishes ron_balance_trace each tick for PX4 ULog. Verify the
logger is running during disarmed trials, the SD card has capacity, the topic
is present and the recording has no dropouts. At 250 Hz allow roughly
32 kB/s plus log overhead for this topic. Use ULog for high-rate analysis.
The Jetson snapshot is downsampled, requires the client to be running and
can miss a short fault. Trace and drive reports share a second TUNNEL
packet slot after normal balance status. Timestamps are PX4 boot time.
Restart the client after reboot. work_us spans CAN reception through trace
preparation. It excludes publication and subsequent housekeeping. late_ticks
counts intervals above 5 ms. Above 12 ms the active control gate trips.
The sent fields reflect driver command bookkeeping, not measured torque or
confirmation of CAN delivery. Phases are boot, disarmed, shadow, ready,
entering closed loop, balancing and fault. The startup checks run continuously.

| Warning bit value | Meaning |
| --- | --- |
| 1 | Requested common correction reaches the motor torque limit |
| 2 | Four alternating lean threshold crossings with gaps at most 400 ms, advisory only |
| 4 | Continuous common saturation for ODRV_BAL_SAT ms, active fault 9 |
| 8 | Increasing base speed and falling lean in the same direction, active fault 8 |

Saturation defaults to 500 ms (100–2000). Divergence requires lean error
above 0.04 rad, outward pitch rate, aligned wheel speed above 40% of the
speed limit, and growth of both absolute lean by over 0.02 rad and speed
by over 8% of the speed limit over ODRV_BAL_RUN ms (160 by default,
60–500). These are provisional commissioning thresholds. Validate under
restraint and check for false trips. Removing torque can cause a fall.

## Extended input

RCG1 remains supported. For RCG2 send one live line per estimate to the
preview or apply client, in the following order.

    motion offset_m height_m velocity_m_s reaction_Nm payload_kg confidence speed_turns_s yaw_rad_s

Wire payload is little-endian <4sQ8f> with RCG2 and a fresh PX4 status echo.
Use confidence 0.8–1.0. Invalid inputs do not renew freshness. RCG1 retains
the original trusted static estimate convention with no dynamic terms.
Offset and velocity are forward-positive in the same equivalent CG frame.
Compute the payload contribution upstream. The mass field is telemetry
only. Reaction is the signed common correction per motor before mixing.

All four optional authorities default to zero. ODRV_CG_LEAD caps prediction
time at 0.1 s. ODRV_CG_FF limits reaction to at most 25% of the torque cap
and 5 Nm. ODRV_EXT_V limits speed to at most half the wheel trip and 10
motor turns/s. ODRV_EXT_Y limits yaw to 2 rad/s. Out-of-range requests are
rejected as a whole. Use fresh, low-latency inputs. The link does not know
the age of buffered upstream joint measurements. During preview shadow
shows the target directly. During apply the CG angle slews. On expiry the
extra speed, yaw and reaction requests drop to zero and CG angle slews
toward neutral. Total motor commands remain torque and slew limited.
The local on-board motion reference takes precedence over external motion.

## Regression

Run the firmware and client tests in BALANCE.md. Then from the PX4 root
with Rust on PATH run the following on Ron Core.

    /opt/px4/ron-sim-venv/bin/python Tools/ron-link/test_plant.py

Tested with MuJoCo 4.2.0 and NumPy 2.5.5. The host test compiles the same
Rust controller with a host panic handler and exercises a synthetic
sagittal model with two wheels, sliding load, pushes, friction and delayed
measurements. This is a math regression. It omits the actual robot dynamics,
real-time scheduler, electrical drive behavior, full estimator and CAN bus.
The firmware unit tests separately exercise timing, kill, stale feedback
and command loss.

## Output logs and isolated direction tests

Use the PX4 high rate logging profile (SDLOG_PROFILE bit 4), keeping the
default topics. Disarmed bench sessions require logging during disarm,
for example SDLOG_MODE 2 with an SD card and adequate free space. Check
logger status and sequence gaps before trusting timing. Custom logger topic
files can override rates. ron_balance_trace is queued every 4 ms. Compare
requests with right_queued and left_queued, write_mask, failed_mask, idle_mask,
tx_errors and encoder ages. Bit zero refers to right, bit one to left.
The last successfully queued value on each tick is mirrored in
actuator_outputs_debug (right then left). NaN denotes no accepted write.
command_mode 1 is motor Nm and 2 is motor turns/s. The legacy sent fields are
software state only. Queue success does not prove delivery or measured torque.

On the unified Ron build the hardware session uses PX4 Commander and
ActuatorTest. Motor 1 selects right and Motor 2 selects left. Leave
the balance controller and mixer stopped for a velocity test. The legacy
balance-only build retains its per-wheel startup arguments.
No persistent parameter grants this authority. Use only after independent
review, with the robot restrained, wheels clear, a physical cutoff, verified
ODrive watchdog and current limits, validated motor configuration and all
other output devices isolated. A velocity cap does not limit stall torque.
The driver must be disarmed and balance and shadow both disabled. Requires
velocity mode, positive velocity/slew limits, valid direction, healthy idle
axes and fresh feedback. Commander applies standard actuator-test checks.
Never bypass the safety switch or kill. The window expires after 30 seconds.
A positive normalized request maps to at most 10 RPM (1/6 motor turns/s), slew at most
0.5 turns/s². A lower ODRV_MAX_VEL still wins. The measured-speed trip
is 1 turn/s (60 RPM) in the commanded direction. During active unified bench
control the selected wheel may be backdriven. The same 60 RPM cutoff
applies in either direction, with no separate reverse timer or rollback
distance limit. Entry and the other wheel still require less than 1.8 RPM
in either direction. Verify the physical direction independently.
The command ceiling does not guarantee
measured speed, and a brief overshoot can trip the test. Refresh within ODRV_CMD_TMO (40 to 200 ms) and the request lease.
The absolute one-second limit includes closed-loop entry. Release, stale data,
invalid request or other-wheel request stops the session. Stop and restart
the driver explicitly for another attempt. An accepted MAVLink command alone
does not demonstrate motion. Check encoder feedback and physical direction.
Use the separate simulation build first. Bench output remains untested on hardware.
