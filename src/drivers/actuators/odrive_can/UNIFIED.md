# Ron unified FMU-v5 image

Build with `make px4_fmu-v5_ron` from the PX4 root. Hardware, shadow and
simulation sessions share one controller, torque mixer and guard.

## Session model

Support the robot and disarm the Pixhawk. Disconnect motor power for
setup. For live feedback, idle recovery and shadow, Ron's ODrive shares
power with the motors. Restrain the chassis, suspend both wheels free
of contact, keep hands clear and have the independent cutoff within
reach. Treat the drives as energized throughout. Verify both axes are
idle and stationary before recovery or shadow. The Ron board startup script starts the
estimator, mixer, controller and guarded boot driver when shadow, HITL
and automatic arming are off. Boot does not arm the robot. No generic actuator
message grants a session either. Verify the installed revision before
working with it. PX4 shell access is privileged. The literal confirmation
argument prevents accidental activation, not malicious access. Isolate
other actuator interfaces separately.

Use `odrive_can status` to inspect the selected session and revoked flag.
To transition, stop the Jetson simulation or test sender, confirm disarm
on both Commander topics, stop the module, confirm it exited and start a
fresh session. The standard stop is always available for shutdown. Never
stop active balancing as a routine mode switch. Mechanically secure the
robot and remove motor power first. The old module instance is destroyed.
The next start requires fresh, mutually consistent disarmed state with
no kill, lockdown, termination, calibration or failsafe flags.

| Status | Selection on the unified build | Data and authority |
| --- | --- | --- |
| 0 | Off | No session. A bare start fails. |
| 1 | `odrive_can start sim` | MuJoCo inputs over TELEM1, torque replies to the simulator. No CAN open. |
| 2 | `odrive_can start shadow` | Live sensors and cyclic wheel feedback. Only GetMotorError remote requests to the idle pair are allowed. |
| 3 | Hardware | Requires explicit confirmation and shadow disabled. With balance enabled, only the armed torque pipeline can drive. With balance disabled and velocity configured, only the restricted disarmed PX4 actuator test is accepted. See COMMISSIONING.md. |
| 4, 5 | Reserved | Former wheel selectors are rejected. |
| 6 | `odrive_can start monitor` | Driver alone. Read-write descriptor, all application frames blocked, including stop. |
| 7 | `odrive_can start query` | Same driver plus idle-only diagnostic remote requests. These can refresh a drive watchdog. |
| 8 | `odrive_can start recover confirm` | Explicit disarmed recovery for one dual-axis board. Allows diagnostic reads and one operator-requested board-wide clear. |

All driver-only sessions require both balance parameters off and a fresh
disarm. They publish feedback, drive diagnostics and odometry without
starting the controller or mixer. Loss of disarm revokes monitoring. None commands idle, so verify the drives
are already idle independently. Monitor cannot resolve an initialization
timeout or fetch telemetry that is only available by remote request.

### Physical work items and messages

The balance controller and mixer run on PX4's `rate_ctrl` work queue,
at the same priority as multicopter rate control and control allocation.
The CAN driver runs on its own `ron_can` queue one priority level above
`nav_and_controllers` and below `rate_ctrl`. Odometry stays on `hp_default`.
Use `work_queue status` during shadow to check the assignments. The driver
samples validation time after copying commands because the controller
can preempt the driver. The 4 ms control period and command deadlines
are unchanged. Only the driver opens CAN. Start `ron_controller` and `ron_mixer`
before shadow or balancing, and stop the driver first. The estimator has no motor
authority. For manually started sessions it runs separately.

### Indoor Hold and wheel odometry

Ron starts balancing in Manual only. In an active hardware session,
PX4 Hold (AUTO_LOITER) rejects steering and targets zero speed and turn.
There is no Navigator path or global position target. An independent
attitude and wheel feedback check still gates torque. A true failsafe,
kill, termination or invalid balance feedback can still remove torque.

PX4's existing `NAV_RCL_ACT=7` requests a regular Hold transition on
the falling edge of manual input after `COM_RC_LOSS_T`. Return (2)
does not enable this behavior. Only for this opt-in, with an armed
rover and a healthy active balance report no older than 100 ms, Commander
exempts Hold from local altitude and local/global position requirements.
The exception cannot start balance or arm the robot. Hold is excluded from
the remembered post-disarm mode. The estimator validity flags retain
their actual values. Other modes keep their requirements.

The matching Ron bridge stops sending manual packets after loss of an
opted-in active session and locks steering through reconnect until disarm.
Explicit stop and startup abort remain separate. The Pixhawk can detect
silence independently if the companion dies. Any other continuous manual
input source can mask that silence.

`ron_odometry` is segment-relative wheel travel corrected for pitch.
Optional `ODRV_HOLD_P` (default zero) captures a resting axle position
after 250 ms and applies only a small longitudinal correction. Stale data,
a segment change, excessive yaw disagreement or displacement over 10 cm
disables the correction for the rest of that Hold. Slip can go undetected.

Optional `ODRV_OD_AID` (default off) publishes body FRD velocity to
`vehicle_visual_odometry` at up to 50 Hz. This requires exclusive use
of that input. EKF2 velocity fusion is separately gated by `EKF2_EV_CTRL`
(velocity only, value 4). The position and orientation fields are unknown.
Wheel velocity does not provide a global origin. Hold operates directly
on local wheel feedback independently of EKF2 velocity fusion.

Host tests cover the mode requirements, simulated feedback and bridge
loss. They do not establish physical stability, timing under load, wheel
calibration, estimator innovations or actual Commander behavior on link loss.

```mermaid
flowchart LR
  subgraph PX4["Pixhawk · PX4"]
    A[vehicle_attitude] --> C
    A --> E
    G[vehicle_angular_velocity] --> C
    R[manual_control_setpoint + ron_balance_cg] --> C
    S[actuator_armed + vehicle_status] --> C
    S --> D
    subgraph Q["rate_ctrl"]
      C[ron_controller] -->|ron_effort| M[ron_mixer]
      M -->|ron_wheel_demand| C
    end
    subgraph CAN["ron_can"]
      D[odrive_can]
    end
    subgraph F["hp_default"]
      E[ron_estimator]
    end
    D -->|ron_drive_feedback| E
    C -->|ron_drive_command| D
    D -->|ron_drive_feedback| C
    E --> O[ron_odometry]
    D --> T[ron_drive_status + wheel_encoders + ron_balance_trace]
    C --> B[ron_balance_status]
  end
  D <-->|CANSimple| W[ODrive axes]
```

| Boundary | Decisions |
|---|---|
| Driver → controller and estimator | `ron_drive_feedback` carries the session start time, mode, driver state, health, idle status, encoder timestamps, raw turns and turns/s, direction signs and separate torque and velocity setpoints. Check command_mode before interpreting either field. Order is right, left. |
| Controller → mixer → controller | The controller samples on its own 4 ms timer. The mixer allocates common and turn effort under torque and slew limits. A valid reply must match the original sample time, arrive within 3999 µs and be bounded. The controller checks IMU age, attitude reset, tilt, rates, upright dwell, compensation, arming, saturation and divergence. |
| Controller → driver | `ron_drive_command` carries the session, timestamp, validity deadline, expected state, gate, authorization, fault, dt and two torque requests. The nested trace is for logging only. The driver appends its CAN write journal. No authority is inferred from the trace. |
| Driver → CAN | Check current session, increasing timestamps, age under 4 ms, gate, driver state, valid sensor deadline, drive feedback, torque and slew bounds. Driver checks command silence on its own ticks after 8 ms (12 ms for the first publication). Changes to cached drive or balance settings revoke motion sessions. A new session requires fresh disarm. |
| Estimator → telemetry | Independent 4 ms sampling, signed wheel travel and pitch/yaw compensation. Session change resets odometry. Consumers must check sample age, segment and validity. |

### Fault and watchdog behavior

```mermaid
stateDiagram-v2
    [*] --> Disarmed
    Disarmed --> Waiting: qualified armed request
    Waiting --> Active: both fresh closed-loop confirmations
    Disarmed --> Fault: interlock or pipeline failure
    Waiting --> Fault: timeout or fault
    Active --> Fault: health, authority or control failure
    Fault --> Fault: no automatic restart
    Fault --> Idle: separate recovery session and explicit clear, both healthy idle
    Idle --> [*]: fresh session required
```

The idle recovery state here represents Disarmed in a separate recovery
session. In a hardware session a fault requests zero and idle once.
Each axis must confirm idle before its diagnostic polling resumes.
Isolation blocks transmission to a failed axis for the rest of the session.
The driver's motor-error polls and the ODrive watchdog run independently
of controller availability. See the timing details below.

### Simulation

The receiver publishes observations on `ron_control_sample`.
Only the controller assembles the tuned input, submits effort to the mixer,
validates the returned torque and advances the guard. A simulated cycle
returns `ron_sim_reply` to the receiver, never a physical drive command.
The receiver checks the generation and timestamp and latches protocol faults
until step zero. Virtual odometry and slip checks use wheel geometry and
signs from the controller reply. A new sequence resets virtual torque history.

The model clock, simulated CG, virtual drive state and sensor sources remain
specific to HIL. The physical arming gates, actuator timing and CAN delivery
still require separate verification. Tuning or geometry changes revoke HIL.
Physical node IDs, watchdog and CAN timeouts do not affect it.

Shadow requires ODRV_BAL_EN=0 and ODRV_BAL_SHDW=1. Missing cyclic encoder
or heartbeat data prevents a valid shadow calculation. The drive must
already be idle. Shadow cannot idle it, clear faults or request missing
telemetry. Only the dedicated recovery session accepts a clear.
Shadow uses the shared watchdog scheduler while disarmed, with fresh
feedback and healthy idle heartbeats from both axes. It sends no state,
mode, setpoint or clear commands. A stale or non-idle axis blocks polling
for the pair. Session revocation stops shadow polling. Monitor remains
passive. A revoked hardware motion session requests zero and idle once.
The driver checks each subsequent idle acknowledgement separately. Treat unacknowledged writes as
unknown drive state. Retain the independent ODrive watchdog and cutoff.

Simulation and shadow revoke on loss of disarmed authority. After an
active hardware session returns to disarmed, a fresh session is required.
On an external disarm from Manual or Hold the hardware driver sends zero
and idle immediately. Both Commander reports must confirm disarm by the
next driver tick. Only fresh idle acknowledgements and encoder updates
from both drives allow a new disarmed session. Re-enabling requires a new
upright dwell and explicit arm. This path cannot clear a latched fault.

One manual reset covers resolved balance stops (1–9 and 11–13), including
sustained torque saturation. It cannot clear an isolated link, a changed
configuration, a bench interlock or a hardware error. The watchdog-only
board reset remains separate inside the driver. Both axes must be
healthy and stationary with zero applied torque. The controller must confirm
upright dwell for the stopped session. Clearing starts a fresh disarmed
session and leaves the saturation threshold and torque limit unchanged.
Disarmed tuning can adjust one setting per Apply. Each arrow press changes
the draft by the displayed increment. Several presses can be applied together
as one value within the parameter's range. Each Apply uses the same idle
checks and fresh session as a gain edit. Speed trip
also scales full-stick speed and the runaway threshold.
The same path supports tilt, pitch/roll rate, upright dwell, saturation
time, divergence time, Hold gain and lean dead zone. Timing edits are
integer milliseconds. ODRV_BAL_DZ is the half-width in radians around
trim plus any active CG correction. It defaults to zero. The proportional
term uses only excess angle beyond this band. Rate damping, measured
wheel feedback, upright qualification and raw tilt trips remain active.
Parameter changes cannot switch an existing mode. Recheck the session
after a fault. The HIL receiver accepts simulation data only while the
driver grants a nonzero generation. New sessions and gaps over 100 ms
require step zero. Stale packets cannot seed the next controller state.
Simulation never automatically switches to a physical mode. The simulator
exits on missed or invalid replies and never substitutes local control.

## Encoder freshness

Driver status reports encoder link and control freshness separately for each
axis. ODRV_FB_TMO governs link freshness. Both wheels must also meet the
30 ms control deadline for motion. A reading exactly 30 ms old meets that
deadline. A stricter link timeout still applies. Missing or future timestamps
are invalid.

## Parameter updates during physical sessions

The driver compares each cached ODrive and balance setting with its live
value on a PX4 update. Unrelated notifications such as gyro calibration
leave the session unchanged. A changed setting or failed read blocks
motion and fault clearing until a new session, even if the value is restored.
The current session retains the original nodes and directions. Active
hardware requests a paired stop on the original nodes. Query and recovery
continue supervising responsive idle axes. Passive monitor stays silent.
Stop and restart explicitly while disarmed to adopt new settings.

## Driver liveness and motion authority

These are separate decisions. A controller failure revokes motion authority.
An unresponsive drive loses all addressed traffic for the session. A
responsive, idle drive can keep its watchdog fed even with a fault latched.

```mermaid
flowchart TD
    H[Healthy motion session] -->|Controller, mixer or drive fault| F[Latch fault and revoke motion]
    H -->|Link failure on either axis| F
    F --> Z[Request zero and idle on both once]
    Z --> C{Check each axis separately}
    C -->|Fresh idle heartbeat and responsive link| P[Continue error queries while idle]
    C -->|Missing response or idle timeout| I[Block all traffic to that axis]
    I --> W[Drive watchdog can expire]
    P -->|Lost communication| I
    P -->|Explicit recovery session and clear| V{Both fresh healthy idle heartbeats?}
    V -->|Yes| D[Disarmed idle]
    V -->|No| L[Remain faulted]
    D -->|New authorized session required| H
```

In hardware, shadow, query and recovery sessions the CAN work item requests
GetMotorError from each communicating axis every 100 ms. The driver
uses the response timestamp independently of the error bits. Faults still
inhibit motion. The same check covers the inactive wheel during a bench
pulse. Monitor and simulation never send physical queries. No
traffic is guaranteed while the driver is stopped or between sessions.

All four polling sessions share one scheduler. Stagger motor-error requests by at least 12 ms.
For each diagnostic health poll, look for encoder age 2–5.5 ms during
the 12 ms preceding the 100 ms due time. This aims for the work tick after
an encoder batch. The timestamp is the software receive time. The first
poll can wait up to 12 ms after obtaining a slot. If no gap appears,
use the next available slot at the due time. In idle query and recovery sessions, `odrive_can details` requests one
four-frame sweep of encoder and controller errors on both axes.
The driver waits for both health replies and a gap after the last request,
spaces reads by at least 50 ms and expires the sweep in one second.
No continuous detail polling runs at idle. Missing detail stays unknown.
PX4 gets battery data from the power module. The driver never requests bus voltage or publishes battery status. If a reply
is missing, allow one repeat only for an idle axis with fresh feedback.
Look for a gap from 32 ms, falling back at 44 ms, strictly inside the
original response window. Driver status groups requests by encoder age
(burst under 2 ms, gap 2–5.5 ms, other above 5.5 ms). A miss records an
unanswered attempt at retry or timeout. Legacy CAN has no transaction
ID, so a late first response could satisfy the repeat. These statistics
cannot by themselves identify which device dropped a frame. This can refresh the drive watchdog once. A late response
cannot undo isolation. Clears and motor commands are never retried by
this mechanism. Retry requires both expected and reported idle, with no pending stop.
Inspect per-axis reply and retry counts and the latched isolation reason
in driver status before ending a session. A reply timeout identifies a
missing timely reply, without distinguishing a dropped request from a
dropped response. Verify on the physical board before relying on recovery.

Initial timing choices for the 250 ms watchdog on Ron (pending bench
validation) are 200 ms for initial acquisition, 30 ms maximum encoder age,
150 ms maximum heartbeat age, 120 ms for an error response only while
both axes report fresh idle and 80 ms during motion or a pending stop.
An outstanding idle request tightens before closed-loop entry without
resetting its original timestamp. Allow 150 ms for
a fresh idle heartbeat after stop. A missing reply, a failed query write
or stale feedback isolates that axis until session restart. A late reply
does not resume polling. A CAN write does not confirm delivery. Idle
confirms the reported drive state, not mechanical standstill. Legacy
CANSimple has no request sequence field. Use one CAN master and no
unsolicited GetMotorError stream. Unrelated addressed CAN traffic or
USB feeds can prevent watchdog expiry. The watchdog timeout starts at
the last feed, not at the original failure. Retain the physical cutoff.

## Operator recovery (one dual-axis ODrive)

During guarded hardware startup, passive wheel rotation does not block a
watchdog-only clear. Both axes must report idle with fresh feedback and
finite velocities. A stale encoder or heartbeat before a clear pauses
recovery. Fresh samples and new confirmed health queries from both nodes
are required before another operator request. There is no automatic clear
or retry. Isolation, non-watchdog errors and failed clear confirmation
remain blocking. Balance fault recovery, tuning and arming retain their
own motion checks.

The following separate procedure covers the explicit recovery session.

Isolate motion and resolve the original fault before clearing. Check the
physical configuration first. Both nodes must belong to the same board.
Stop the previous session and the controller and mixer. Keep PX4 disarmed
and both balance flags off. Start recovery as above. With exclusive link
access, use the explicit ron-link clear command in BALANCE.md. Starting
recovery alone never clears anything. The client saves both pre-clear
reports under ~/.local/state/ron-px4/recovery before sending its request.
Absent subsystem detail is unknown, not evidence of a healthy subsystem.

PX4 checks fresh idle heartbeats, node mapping, report echo and incident
identity. A new health poll can temporarily leave a previously confirmed
link awaiting a reply. PX4 holds the original clear request for at most
20 ms from local receipt and rechecks the same incident, idle state,
configuration and both link confirmations before sending. A missing
reply or lost eligibility results in refusal. The driver never retries
a clear on CAN. One CAN clear addressed to the right node clears the entire board.
No state, setpoint or controller mode frames are permitted. The driver
stays faulted until both idle heartbeats are healthy and newer than the
write. Failed delivery, lost confirmation or recurrence leaves it faulted.
A retry requires a fresh session and operator request. Success maps to
Disarmed (idle). No motion authority is restored.

Diagnostic reads can refresh both watchdogs. Stopping recovery or switching
to passive monitoring may trigger another expiry within 250 ms on Ron.
This is not a transfer to motor control. Verify fault state again before
any other session. The new recovery flow requires physical commissioning.

## Simulation and acceptance

Use [the Jetson loop](../../../../Tools/ron-sim/README.md) after starting
the sim session. Both HIL packet formats use the same BalanceTuning parameter
mapping as hardware and shadow. Each session snapshots the four gains, trim,
wheel signs, speed, torque, slew, tilt and rate limits and both guard timers.
Changing a shared tuning or geometry setting revokes the session. Stop and restart it while
disarmed to load new values. Unconfigured tuning produces a trip with zero
torque. HIL keeps the 4 ms model clock and simulated CG. Only selected PX4 manual controls steer Ron. Sensor packet bytes 40 through 47 must be zero. The inhibit word still trips the controller.
Physical enable, arming and output authority remain separate from tuning.
The same Rust math executes, but HIL bypasses the live estimator,
physical sampling timer, production CAN and arming path. Results do not
qualify the drive for powered operation.

Run `bash test-balance.sh` in this directory with the GTest environment
in BALANCE.md. It exercises the CAN open/write path under both compile
variants, session selection, invalid/stale transitions, Rust lease and
controller behavior, and the PX4 actuator-test handler and velocity output with fake devices.
After the unified build, run `bash test-stages.sh` for the fake CAN command consumer and virtual exchange, and `bash test-module-boundaries.sh` for compiled topic ownership. Run the MuJoCo check separately.

Before powered testing, verify the unified image on an isolated bench.
Check disarmed reboot with no automatic session, repeat simulation and
link loss and use an independent CAN monitor. Expect no driver frames in
simulation. In shadow, verify only GetMotorError RTRs (DLC 8) to both
configured nodes, increasing reply counts and valid traces with zero sent
torque over multiple watchdog periods. Verify polling stops on shutdown
and session revocation. Check fresh session requirements.
Treat every step as unverified until measured. Never qualify real motion
from a simulated pass.

## FMUv5 CAN clock regression

The Ron unified application builds NuttX in a private source tree under
its build directory. Shared in-source NuttX objects can outlive the
configuration that produced them. In particular a previous simulation
build can leave stm32_rcc.o without CAN1EN even while .config lists CAN1.
That leaves /dev/can0 registered but opening it times out before any frames.

After changing NuttX sources, rerun CMake so the private tree reflects the
tracked source revisions and changes. Add new source files to the Git index
before configuration. Inspect the final ELF independently with

    python3 boards/px4/fmu-v5/check_ron_clock.py arm-none-eabi-objdump build/px4_fmu-v5_ron/px4_fmu-v5_ron.elf

The packaging step checks this automatically. A different compiler can
produce a different instruction sequence. If the check cannot identify
the clock write, inspect stm32_clockconfig and update the verifier before
deploying. The relevant STM32F76x register is RCC_APB1ENR bit 25.

For an isolated bench check, disconnect external CAN with power off.
With independent Pixhawk power and both balance flags off, start only
monitor mode. Confirm CAN baud 1000000, publication of ron_drive_status,
zero writes, inactive mixer and controller, then stop the monitor. Zero
incoming frames are expected with no cable. This does not verify wiring
or drive response.
