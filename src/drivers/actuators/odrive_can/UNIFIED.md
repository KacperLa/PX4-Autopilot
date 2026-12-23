# Ron unified FMU-v5 image

Build with `make px4_fmu-v5_ron` from the PX4 root. This is a distinct
package from the dedicated balance and simulation targets. The shared
image links one copy of the Rust controller, torque mixer and guard.
The dedicated simulation image remains available for physically isolated
development. It omits the ODrive driver entirely.

## Session model

Start with the robot supported, motor power physically isolated and the
Pixhawk disarmed. On the unified target, there is no automatic output
session, including when the rover startup script requests a bare driver
start. A saved parameter never selects a session. No generic actuator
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
| 2 | `odrive_can start shadow` | Live sensors and passive wheel feedback. Read-only CAN descriptor, no driver frame writes. |
| 3 | Hardware | Requires the hardware selector, explicit confirm argument, balance enabled and shadow disabled. Physical output still requires existing arming, preconditions and safety gates. |
| 4, 5 | Right or left commissioning | Separate one-shot session. Requires the matching bench selector, explicit confirm argument and both balance and shadow off. See COMMISSIONING.md. |
| 6 | `odrive_can start monitor` | Driver alone. Read-write descriptor, all application frames blocked, including stop. |
| 7 | `odrive_can start query` | Same driver plus idle-only diagnostic remote requests. These can refresh a drive watchdog. |
| 8 | `odrive_can start recover confirm` | Explicit disarmed recovery for one dual-axis board. Allows diagnostic reads and one operator-requested board-wide clear. |

All driver-only sessions require both balance parameters off and a fresh
disarm. They publish feedback, drive diagnostics and odometry without
starting the controller or mixer. Loss of disarm or a parameter notification
revokes monitoring. None commands idle, so verify the drives
are already idle independently. Monitor cannot resolve an initialization
timeout or fetch telemetry that is only available by remote request.

For live shadow or hardware sessions, start `ron_controller` and
`ron_mixer` separately before the driver. Each is a PX4 work item.
The driver publishes ron_control_sample, the controller publishes ron_effort
and the mixer returns ron_wheel_demand. Only the driver accesses CAN.
A missing, mismatched or late response revokes the session (fault 11).
Stop the driver before stopping either stage. Bench and simulation remain
separate. On the unified image the serial simulator uses the same controller and
mixer work items. Start both before simulation. The virtual backend shares
CANSimple motion decoding, fault details and torque encoding with the real
driver. It retains its simulated clock, gains, fault latch and virtual
closed-loop state. The receiver waits for a matching reply for less than
one nominal control period and trips on failure. It never opens CAN.
This tests the work items, not NuttX, bus timing or hardware arming.

Shadow requires ODRV_BAL_EN=0 and ODRV_BAL_SHDW=1. Missing cyclic encoder
or heartbeat data prevents a valid shadow calculation. The drive must
already be idle. Shadow cannot idle it, clear faults or request missing
telemetry. Only the dedicated recovery session accepts a clear.
Read-only CAN means no application writes. It does not mean electrical
listen-only mode at the transceiver. A revoked motion session requests zero and idle once.
The driver checks each subsequent idle acknowledgement separately. Treat unacknowledged writes as
unknown drive state. Retain the independent ODrive watchdog and cutoff.

Simulation and shadow revoke on loss of disarmed authority. After an
active hardware session returns to disarmed, a fresh session is required.
Parameter changes cannot switch an existing mode. Recheck the session
after a fault. The HIL receiver accepts simulation data only while the
driver grants a nonzero generation. New sessions and gaps over 100 ms
require step zero. Stale packets cannot seed the next controller state.
Simulation never automatically switches to a physical mode. The simulator
exits on missed or invalid replies and never substitutes local control.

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

In hardware, bench, query and recovery sessions the CAN work item requests
GetMotorError from each communicating axis every 100 ms. The driver
uses the response timestamp independently of the error bits. Faults still
inhibit motion. The same check covers the inactive wheel during a bench
pulse. Monitor, shadow and simulation never send physical queries. No
traffic is guaranteed while the driver is stopped or between sessions.

Initial timing choices for the 250 ms watchdog on Ron (pending bench
validation) are 200 ms for initial acquisition, 30 ms maximum encoder age,
150 ms maximum heartbeat age, 80 ms for an error response and 150 ms for
a fresh idle heartbeat after stop. A missing reply, a failed query write
or stale feedback isolates that axis until session restart. A late reply
does not resume polling. A CAN write does not confirm delivery. Idle
confirms the reported drive state, not mechanical standstill. Legacy
CANSimple has no request sequence field. Use one CAN master and no
unsolicited GetMotorError stream. Unrelated addressed CAN traffic or
USB feeds can prevent watchdog expiry. The watchdog timeout starts at
the last feed, not at the original failure. Retain the physical cutoff.

## Operator recovery (one dual-axis ODrive)

Isolate motion and resolve the original fault before clearing. Check the
physical configuration first. Both nodes must belong to the same board.
Stop the previous session and the controller and mixer. Keep PX4 disarmed
and both balance flags off. Start recovery as above. With exclusive link
access, use the explicit ron-link clear command in BALANCE.md. Starting
recovery alone never clears anything. The client saves both pre-clear
reports under ~/.local/state/ron-px4/recovery before sending its request.
Absent subsystem detail is unknown, not evidence of a healthy subsystem.

PX4 checks fresh idle heartbeats, node mapping, report echo and incident
identity. One CAN clear addressed to the right node clears the entire board.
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
the sim session. The MuJoCo gains and sample time remain simulation
fixtures in hil.rs. No HIL tuning values are copied into physical parameters.
The same Rust math executes, but HIL bypasses the live estimator,
work-queue scheduling, production CAN and arming path. Results do not
qualify the drive for powered operation.

Run `bash test-balance.sh` in this directory with the GTest environment
in BALANCE.md. It exercises the CAN open/write path under both compile
variants, session selection, invalid/stale transitions, Rust lease and
controller behavior, and the production bench method with fake devices.
Run the MuJoCo check separately. Preserve the two dedicated packages.

Before powered testing, verify the unified image on an isolated bench.
Check disarmed reboot with no automatic session, repeat simulation and
link loss, observe no application frames from this driver in sim and
shadow using an independent CAN monitor, check shadow telemetry and
command inhibition, then verify shutdown and fresh session requirements.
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
