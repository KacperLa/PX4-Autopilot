/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "ODriveCAN.hpp"
#include "BalanceCg.hpp"

#include <cerrno>
#include "DiagnosticRequest.hpp"
#include <cmath>
#include <cfloat>
#include <mathlib/mathlib.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <nuttx/can/can.h>
#include <px4_platform_common/log.h>

using namespace time_literals;

// Keep CAN service above estimation without sharing the rate controller's thread.
static constexpr px4::wq_config_t ron_can_queue{
	"wq:ron_can", px4::wq_configurations::hp_default.stacksize,
	px4::wq_configurations::nav_and_controllers.relative_priority + 1
};
static_assert(ron_can_queue.relative_priority < px4::wq_configurations::rate_ctrl.relative_priority
	      && ron_can_queue.relative_priority > px4::wq_configurations::INS0.relative_priority
	      && ron_can_queue.relative_priority > px4::wq_configurations::hp_default.relative_priority,
	      "Ron CAN must run below rate control and above estimation and default work");

// Single writer on the ODrive work queue, read by the MAVLink receiver.
// Only a generation token crosses the boundary. No live driver pointer.
extern "C" void ron_sim_dma_fast(bool fast);
static uint32_t sim_generation;
static uint32_t next_generation;
extern "C" uint32_t ron_sim_generation()
{
	return __atomic_load_n(&sim_generation, __ATOMIC_ACQUIRE);
}

bool ODriveCAN::session_disarmed()
{
	actuator_armed_s a{};
	vehicle_status_s s{};
	return _armed_sub.copy(&a) && _status_sub.copy(&s) && ron::disarmed(hrt_absolute_time(), a, s);
}

extern "C" int can_devinit(void);

ModuleBase::Descriptor ODriveCAN::desc{task_spawn, custom_command, print_usage};

ODriveCAN::ODriveCAN() :
	ScheduledWorkItem(MODULE_NAME, ron_can_queue), ModuleParams(nullptr)
{
}

ODriveCAN::~ODriveCAN()
{
	__atomic_store_n(&sim_generation, 0u, __ATOMIC_RELEASE);
	_poll.update(false, _session, true, ron_sim_dma_fast);
	if (_registered) { _command_sub.unregisterCallback(); }
	send_zero_and_idle();
	close_can();
}

int ODriveCAN::init()
{
	// Ignore retained parameter notifications from before this session.
	parameter_update_s previous{};
	_parameter_update_sub.copy(&previous);
	updateParams();

	if (_boot_wait) {
		_session = ron::boot_session(_param_balance.get(), _param_bal_shdw.get(),
					     _param_control_mode.get() == int32_t(odrive_can::ControlMode::Torque));

		if (_session == ron::Session::Off) {
			PX4_ERR("invalid boot balance settings");
			return PX4_ERROR;
		}

		_boot_wait = _session == ron::Session::Hardware;
	}

	if (_session != ron::Session::Sim && (_param_node_right.get() < 0 || _param_node_right.get() >= 63
	    || _param_node_left.get() < 0 || _param_node_left.get() >= 63
	    || _param_node_right.get() == _param_node_left.get())) {
		PX4_ERR("invalid CAN node pair");
		return PX4_ERROR;
	}
	if (!session_disarmed() || !ron::compatible(_session, _param_balance.get(), _param_bal_shdw.get())) {
		PX4_ERR("fresh disarm and compatible session parameters required");
		return PX4_ERROR;
	}
	_session_id = hrt_absolute_time();
	if (_session == ron::Session::Hardware && !_param_balance.get()) {
		if (_param_control_mode.get() != int32_t(odrive_can::ControlMode::Velocity)) { return PX4_ERROR; }
		_bench.opened = _session_id;

	} else if (_session == ron::Session::Shadow || _session == ron::Session::Hardware) {
		_registered = _command_sub.registerCallback();

		if (!_registered) {
			PX4_ERR("drive command callback unavailable");
			return PX4_ERROR;
		}
	}

	if (_session == ron::Session::Sim) {
		_generation = ++next_generation;
		if (!_generation) { _generation = ++next_generation; }
	}
	ScheduleOnInterval(4000);
	return PX4_OK;
}

bool ODriveCAN::open_can()
{
	if (_session != ron::Session::Shadow && !ron::telemetry(_session) && !ron::can_write(_session)) { return false; }
	if (can_devinit() != PX4_OK && errno != EEXIST) {
		PX4_ERR("CAN device initialization failed (%d)", errno);
		return false;
	}

	// NuttX can_write reads the per-open reader's msgalign. Only opens
	// with read access initialize that state. Share one handle for RX/TX.
	_fd = ::open("/dev/can0", O_RDWR | O_NONBLOCK);

	if (_fd < 0) {
		PX4_ERR("opening /dev/can0 failed (%d)", errno);
		return false;
	}

	struct canioc_bittiming_s timing{};

	if (::ioctl(_fd, CANIOC_GET_BITTIMING, reinterpret_cast<unsigned long>(&timing)) == PX4_OK) {
		_can_baud = timing.bt_baud;
	}

	return true;
}

void ODriveCAN::close_can()
{
	if (_fd >= 0) {
		::close(_fd);
		_fd = -1;
	}
}

uint8_t ODriveCAN::configured_node(unsigned axis) const
{
	return static_cast<uint8_t>(axis == 0 ? _param_node_right.get() : _param_node_left.get());
}

void ODriveCAN::receive_frames()
{
	if (_fd < 0) {
		return;
	}

	// Bound work per tick even when the CAN RX queue is continuously busy.
	for (unsigned n = 0; n < 32; ++n) {
		can_msg_s message{};
		const ssize_t count = ::read(_fd, &message, sizeof(message));

		if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
			break;
		}

		if (count < static_cast<ssize_t>(CAN_MSGLEN(0)) || count > static_cast<ssize_t>(sizeof(message))) {
			++_diag.rx_errors;
			break;
		}

		if (message.cm_hdr.ch_rtr || message.cm_hdr.ch_id > 0x7ff || message.cm_hdr.ch_dlc > 8
		    || count < static_cast<ssize_t>(CAN_MSGLEN(message.cm_hdr.ch_dlc))) {
			++_diag.rx_errors;
			continue;
		}

		odrive_can::Frame frame{};
		frame.id = message.cm_hdr.ch_id;
		frame.length = message.cm_hdr.ch_dlc;
		memcpy(frame.data, message.cm_data, frame.length);

		int axis_index{-1};

		for (unsigned i = 0; i < AxisCount; ++i) {
			if (odrive_can::node_id(frame.id) == configured_node(i)) {
				axis_index = static_cast<int>(i);
				break;
			}
		}

		if (axis_index < 0) {
			continue;
		}

		const hrt_abstime now = hrt_absolute_time();
		Axis &axis = _axes[axis_index];
		++_rx_frame_count;

		const auto motion = odrive_can::receive_motion(axis, frame, now);
		if (motion == odrive_can::MotionFrame::Heartbeat) {
			_detail[axis_index].heartbeat(now, axis.heartbeat);
		}
		if (motion != odrive_can::MotionFrame::Other) { continue; }

		const bool detail = _detail[axis_index].receive(now, frame);
		if (detail && odrive_can::command(frame.id) == odrive_can::Command::GetMotorError) {
			_link[axis_index].reply(now);
		}
	}
}

bool ODriveCAN::transmit(const odrive_can::Frame &frame)
{
	const bool hardware = _session == ron::Session::Hardware;
	const bool board_clear = odrive_can::command(frame.id) == odrive_can::Command::ClearErrors;

	if (_boot_wait && (!_boot_poll || !hardware || (!board_clear
	    && odrive_can::command(frame.id) != odrive_can::Command::GetMotorError))) { return false; }

	if (hardware && (_boot_wait || board_clear)
	    && (_revoked || _config_changed || _parameter_update_sub.updated() || !session_disarmed())) { return false; }

	const auto destination = odrive_can::node_id(frame.id);
	for (unsigned i = 0; i < AxisCount; ++i) {
		if (destination == configured_node(i) && _link[i].isolated) { return false; }
	}

	if (_revoked && ron::can_write(_session)) {
		// After a stop only a verified idle axis may receive a health query.
		const unsigned i = destination == configured_node(0) ? 0 : 1;
		if (destination != configured_node(i) || _link[i].stopping || !frame.remote_request
		    || frame.length != 8 || odrive_can::command(frame.id) != odrive_can::Command::GetMotorError) {
			return false;
		}
	}

	if (!ron::can_write(_session) || _boot_wait || board_clear) {
		const auto right = configured_node(0);
		const auto left = configured_node(1);
		const bool recovery = _session == ron::Session::Recover || hardware;
		// Shadow shares the health scheduler, never the recovery or motion authority.
		const bool shadow_poll = _session == ron::Session::Shadow
					 && odrive_can::command(frame.id) == odrive_can::Command::GetMotorError
					 && session_disarmed() && !configuration_changed();
		const bool query = (_session == ron::Session::Query || recovery || shadow_poll)
				   && ron::diagnostic_request(frame, right, left);
		const auto node = odrive_can::node_id(frame.id);
		const bool clear = recovery && _clear_window && !_config_changed && !_parameter_update_sub.updated() && !frame.remote_request && frame.length == 0
				   && node == right && right != left && left < 63
				   && odrive_can::command(frame.id) == odrive_can::Command::ClearErrors;

		if (_revoked || (!query && !clear)) { return false; }
	}
	if (odrive_can::node_id(frame.id) >= 63 || _fd < 0 || frame.id > 0x7ff || frame.length > 8) {
		return false;
	}

	can_msg_s message{};
	message.cm_hdr.ch_id = frame.id;
	message.cm_hdr.ch_dlc = frame.length;
	message.cm_hdr.ch_rtr = frame.remote_request;
	// NuttX parses a write as a stream of frames. RTR carries a requested
	// DLC in the header but no data bytes, even for an eight-byte reply.
	const size_t payload = frame.remote_request ? 0 : frame.length;
	memcpy(message.cm_data, frame.data, payload);

	const size_t length = CAN_MSGLEN(payload);
	errno = 0;
	const ssize_t count = ::write(_fd, &message, length);
	_last_write_result = count;
	_journal.record(odrive_can::node_id(frame.id) == configured_node(0) ? 0 : 1, frame,
			count == static_cast<ssize_t>(length));

	if (count != static_cast<ssize_t>(length)) {
		++_tx_error_count;
		++_tx_write_error_count;
		_last_tx_errno = count < 0 ? errno : 0;
		return false;
	}

	++_diag.tx_frames;
	return true;
}

bool ODriveCAN::transmit_both(const odrive_can::Frame &right, const odrive_can::Frame &left)
{
	// Do not short-circuit: always make a best effort to command both axes.
	const bool right_ok = transmit(right);
	const bool left_ok = transmit(left);
	return right_ok && left_ok;
}

bool ODriveCAN::send_setpoints(float right, float left)
{
	if (_param_control_mode.get() == static_cast<int32_t>(odrive_can::ControlMode::Velocity)) {
		return transmit_both(
			       odrive_can::set_input_velocity(configured_node(0), right),
			       odrive_can::set_input_velocity(configured_node(1), left));
	}

	return transmit_both(
		       odrive_can::set_input_torque(configured_node(0), right),
		       odrive_can::set_input_torque(configured_node(1), left));
}

bool ODriveCAN::send_zero_and_idle()
{
	if (!ron::can_write(_session) || _revoked) { return false; }
	if (_fd < 0) {
		return false;
	}

	const bool zero_ok = send_setpoints(0.f, 0.f);
	const bool idle_ok = transmit_both(
			     odrive_can::set_axis_state(configured_node(0), odrive_can::AxisState::Idle),
			     odrive_can::set_axis_state(configured_node(1), odrive_can::AxisState::Idle));
	_last_idle_command = hrt_absolute_time();
	_axes[0].applied_setpoint = 0.f;
	_axes[1].applied_setpoint = 0.f;
	return zero_ok && idle_ok;
}

bool ODriveCAN::configuration_valid() const
{
	if (_param_node_right.get() < 0 || _param_node_right.get() >= 63 ||
	    _param_node_left.get() < 0 || _param_node_left.get() >= 63 ||
	    _param_node_right.get() == _param_node_left.get()) {
		return false;
	}

	if (_param_watchdog_ms.get() <= 0 || _param_watchdog_ms.get() <= _param_command_timeout_ms.get()) {
		return false;
	}

	if (_param_control_mode.get() == static_cast<int32_t>(odrive_can::ControlMode::Velocity)) {
		return _param_max_velocity.get() > FLT_EPSILON && _param_velocity_slew.get() > FLT_EPSILON;
	}

	if (_param_control_mode.get() == static_cast<int32_t>(odrive_can::ControlMode::Torque)) {
		return _param_max_torque.get() > FLT_EPSILON && _param_torque_slew.get() > FLT_EPSILON;
	}

	return false;
}

bool ODriveCAN::axes_ready(hrt_abstime now) const
{
	const hrt_abstime heartbeat_timeout = static_cast<hrt_abstime>(_param_heartbeat_timeout_ms.get()) * 1000;
	const hrt_abstime feedback_timeout = static_cast<hrt_abstime>(_param_feedback_timeout_ms.get()) * 1000;

	for (const Axis &axis : _axes) {
		if (axis.heartbeat_timestamp == 0 || now - axis.heartbeat_timestamp > heartbeat_timeout
		    || axis.encoder_timestamp == 0 || now - axis.encoder_timestamp > feedback_timeout
		    || !axis.heartbeat.healthy()) {
			return false;
		}
	}

	return true;
}

bool ODriveCAN::axes_closed_loop(hrt_abstime now) const
{
	if (!axes_ready(now)) {
		return false;
	}

	for (const Axis &axis : _axes) {
		if (axis.heartbeat.axis_state != static_cast<uint8_t>(odrive_can::AxisState::ClosedLoopControl)) {
			return false;
		}
	}

	return true;
}

void ODriveCAN::enter_fault(const char *reason, uint8_t code)
{
	if (_state != DriverState::FaultLatched) {
		_fault_id = code;
		strncpy(_fault_reason, reason, sizeof(_fault_reason) - 1);
		_fault_reason[sizeof(_fault_reason) - 1] = '\0';
		PX4_ERR("fault latched: %s", _fault_reason);
		stop_once();
	}

	_state = DriverState::FaultLatched;
}

float ODriveCAN::slew(unsigned axis, float target, float rate, hrt_abstime now)
{
	if (_last_output_update == 0 || rate <= FLT_EPSILON) {
		return 0.f;
	}

	const float elapsed_s = math::constrain(static_cast<float>(now - _last_output_update) * 1e-6f, 0.f, 0.1f);
	const float maximum_step = rate * elapsed_s;
	const float difference = math::constrain(target - _axes[axis].applied_setpoint, -maximum_step, maximum_step);
	return _axes[axis].applied_setpoint + difference;
}

bool ODriveCAN::drive(hrt_abstime now, float right_input, float left_input)
{
	if (_state == DriverState::FaultLatched) {
		return true;
	}

	if (!configuration_valid()) {
		enter_fault("unsafe or incomplete parameter configuration");
		return true;
	}

	if (_last_control_update == 0
	    || now - _last_control_update > static_cast<hrt_abstime>(_param_command_timeout_ms.get()) * 1000) {
		enter_fault("PX4 actuator command timeout");
		return true;
	}

	if (!axes_ready(now)) {
		enter_fault("ODrive heartbeat, feedback, or health failure");
		return true;
	}

	if (_state == DriverState::Disarmed) {
		if (!_link[0].motion_ready(now) || !_link[1].motion_ready(now)) {
			enter_fault("unconfirmed drive link", 12);
			return true;
		}
		const auto mode = static_cast<odrive_can::ControlMode>(_param_control_mode.get());
		bool ok = transmit_both(odrive_can::set_controller_mode(configured_node(0), mode),
					odrive_can::set_controller_mode(configured_node(1), mode));
		ok = send_setpoints(0.f, 0.f) && ok;
		ok = ok && transmit_both(
			     odrive_can::set_axis_state(configured_node(0), odrive_can::AxisState::ClosedLoopControl),
			     odrive_can::set_axis_state(configured_node(1), odrive_can::AxisState::ClosedLoopControl));

		if (!ok) {
			enter_fault("CAN write failed while arming");
			return true;
		}

		_state = DriverState::WaitingForClosedLoop;
		_state_transition_timestamp = now;
		_last_output_update = now;
		return true;
	}

	if (_state == DriverState::WaitingForClosedLoop) {
		if (axes_closed_loop(now) && _axes[0].heartbeat_timestamp > _state_transition_timestamp
		    && _axes[1].heartbeat_timestamp > _state_transition_timestamp) {
			_state = DriverState::Active;
			_last_output_update = now;
			PX4_INFO("both axes entered closed loop");

		} else if (now - _state_transition_timestamp > ClosedLoopEntryTimeoutUs) {
			enter_fault("closed-loop entry timeout");
			return true;
		}

		if (!send_setpoints(0.f, 0.f)) {
			enter_fault("CAN write failed while waiting for closed loop");
		}

		return true;
	}

	if (!axes_closed_loop(now)) {
		enter_fault("axis unexpectedly left closed loop");
		return true;
	}

	// Rust already applied torque and slew limits in physical units.
	const float right = right_input;
	const float left = left_input;

	if (!send_setpoints(right, left)) {
		enter_fault("CAN setpoint write failed");
		return true;
	}

	_axes[0].applied_setpoint = right;
	_axes[1].applied_setpoint = left;
	_last_output_update = now;
	return true;
}

void ODriveCAN::publish_feedback(hrt_abstime now)
{
	const hrt_abstime timeout = static_cast<hrt_abstime>(_param_feedback_timeout_ms.get()) * 1000;

	if (_axes[0].encoder_timestamp == 0 || _axes[1].encoder_timestamp == 0
	    || now - _axes[0].encoder_timestamp > timeout || now - _axes[1].encoder_timestamp > timeout) {
		return;
	}

	wheel_encoders_s feedback{};

	for (unsigned i = 0; i < AxisCount; ++i) {
		int sign = 1;
		sign = i == 0 ? _param_right_sign.get() : _param_left_sign.get();
		if (sign != 1 && sign != -1) { return; }
		feedback.wheel_angle[i] = _axes[i].encoder.position_turns * M_TWOPI_F * sign;
		feedback.wheel_speed[i] = _axes[i].encoder.velocity_turns_s * M_TWOPI_F * sign;
	}

	// Use the older measurement so repeated publications cannot hide a stalled wheel feed.
	feedback.timestamp = math::min(_axes[0].encoder_timestamp, _axes[1].encoder_timestamp);
	_wheel_encoders_pub.publish(feedback);
}

void ODriveCAN::publish_esc_status(hrt_abstime now)
{
	esc_status_s status{};
	status.timestamp = now;
	status.counter = ++_esc_counter;
	status.esc_count = AxisCount;
	status.esc_connectiontype = esc_status_s::ESC_CONNECTION_TYPE_CAN;

	for (unsigned i = 0; i < AxisCount; ++i) {
		const bool online = _axes[i].heartbeat_timestamp != 0
				    && now - _axes[i].heartbeat_timestamp <= static_cast<hrt_abstime>(_param_heartbeat_timeout_ms.get()) * 1000;

		if (online) {
			status.esc_online_flags |= 1u << i;
		}

		if (online && _axes[i].heartbeat.axis_state == static_cast<uint8_t>(odrive_can::AxisState::ClosedLoopControl)) {
			status.esc_armed_flags |= 1u << i;
		}

		status.esc[i].timestamp = _axes[i].heartbeat_timestamp;
		status.esc[i].esc_errorcount = _detail[i].count;
		status.esc[i].esc_rpm = static_cast<int32_t>(lroundf(_axes[i].encoder.velocity_turns_s * 60.f));
		status.esc[i].esc_state = _axes[i].heartbeat.axis_state;
		status.esc[i].actuator_function = esc_report_s::ACTUATOR_FUNCTION_MOTOR1 + i;

		if (!_axes[i].heartbeat.healthy()) {
			status.esc[i].failures = 1u << esc_report_s::FAILURE_GENERIC;
		}
	}

	_esc_status_pub.publish(status);
}

// A final stop request can feed the watchdog. Never repeat it while waiting
// for the acknowledgement, and never write to a quarantined node.
void ODriveCAN::stop_once()
{
	if (!ron::can_write(_session) || _revoked) { return; }
	send_zero_and_idle();
	_revoked = true;
	const auto sent = hrt_absolute_time();
	for (auto &link : _link) { link.expect_idle(sent); }
}

// The board-wide clear must never erase an unrelated fault, even one
// masked by a later heartbeat in the same receive batch.
bool ODriveCAN::watchdog_pair(hrt_abstime now, bool *waiting) const
{
	if (waiting) { *waiting = false; }
	if (_session != ron::Session::Hardware || _state != DriverState::Disarmed || _revoked || _fault_id
	    || _param_balance.get() != 1 || !configuration_valid() || _config_changed
	    || _param_control_mode.get() != int32_t(odrive_can::ControlMode::Torque)) { return false; }

	bool expired = false;
	bool stale = false;

	for (unsigned i = 0; i < AxisCount; ++i) {
		const auto &a = _axes[i];
		const auto &h = a.heartbeat;

		if (_link[i].isolated || _link[i].stopping || _detail[i].other_fault || _detail[i].value[0]
		    || h.axis_state != uint8_t(odrive_can::AxisState::Idle) || ron::error_flags(h)
		    || (h.axis_error & ~0x800u) || !ron::finite_float(a.encoder.velocity_turns_s)) {
			return false;
		}

		// Idle is a drive state. Passive rotation is not a torque request.
		stale |= !ron::fresh(now, a.heartbeat_timestamp, ron::DriveLink::IdleUs)
			 || !ron::encoder_fresh(now, a.encoder_timestamp);
		expired |= h.axis_error == 0x800u;
	}

	// Only a pre-write sample gap is transient. Never replay an attempted clear.
	if (waiting) { *waiting = stale && expired && !_clear.sent; }

	return !stale && (expired || _clear.result == 1);
}

bool ODriveCAN::balance_clear_ready(hrt_abstime now)
{
	if (!_revoked || _boot_wait || _session != ron::Session::Hardware || _state != DriverState::FaultLatched
	    || !ron::recoverable_stop(_fault_id) || _param_balance.get() != 1 || configuration_changed() || !configuration_valid()
	    || _param_control_mode.get() != int32_t(odrive_can::ControlMode::Torque)
	    || !session_disarmed() || !axes_ready(now)) { return false; }

	for (unsigned i = 0; i < AxisCount; ++i) {
		const auto &a = _axes[i];
		const auto &link = _link[i];

		if (link.isolated || link.stopping || link.failed_at || !ron::fresh(now, link.answered, 220000)
		    || _detail[i].trip || _detail[i].value[0] || !ron::finite_float(a.applied_setpoint) || fabsf(a.applied_setpoint) > 0.f
		    || a.heartbeat.axis_state != uint8_t(odrive_can::AxisState::Idle)
		    || !ron::encoder_fresh(now, a.encoder_timestamp) || !ron::finite_float(a.encoder.velocity_turns_s)
		    || fabsf(a.encoder.velocity_turns_s) >= 0.03f) { return false; }
	}

	// Require a current disarmed evaluation from this exact stopped session.
	ron_drive_command_s cmd{};
	_command_sub.copy(&cmd);
	return cmd.session == _session_id && cmd.state == uint8_t(_state) && cmd.fault == _fault_id
	       && cmd.gate == uint8_t(ron::Gate::Disarmed) && !cmd.authorized && cmd.trace.inhibits == 0
	       && cmd.timestamp > _last_idle_command && ron::fresh(now, cmd.timestamp, 8000);
}

void ODriveCAN::restart_disarmed(hrt_abstime now)
{
	// Discard the entire old command stream. The controller sees a new
	// session, resets its integrators and requires a new upright dwell.
	_session_id = now;
	_last_command = _first_feedback = _last_control_update = _last_output_update = 0;
	_saw_disarm = false;
	_fault_id = 0;
	strncpy(_fault_reason, "none", sizeof(_fault_reason));
	_state = DriverState::Disarmed;
	_revoked = false;
	publish_snapshot(now);
}

void ODriveCAN::service_links(hrt_abstime now)
{
	using namespace odrive_can;
	using Action = ron::DriveLink::Action;
	const bool shadow = _session == ron::Session::Shadow;
	if (_fd < 0 || !(shadow || ron::can_write(_session) || _session == ron::Session::Query
			 || _session == ron::Session::Recover)) { return; }

	if (shadow && (_revoked || _state != DriverState::Disarmed)) { return; }

	bool failed[AxisCount]{};
	bool pair_idle = _state == DriverState::Disarmed || _state == DriverState::FaultLatched;
	for (unsigned i = 0; i < AxisCount; ++i) {
		pair_idle &= (!shadow || (_axes[i].heartbeat.healthy() && !_detail[i].trip))
			     && !_link[i].isolated && !_link[i].stopping
			     && _axes[i].heartbeat.axis_state == uint8_t(AxisState::Idle)
			     && ron::fresh(now, _axes[i].heartbeat_timestamp, ron::DriveLink::IdleUs)
			     && ron::encoder_fresh(now, _axes[i].encoder_timestamp);
	}
	for (unsigned i = 0; i < AxisCount; ++i) {
		auto &link = _link[i];
		const auto &axis = _axes[i];
		const bool idle = axis.heartbeat.axis_state == static_cast<uint8_t>(AxisState::Idle);
		const bool idle_required = _revoked || _state == DriverState::Disarmed
					   || _state == DriverState::FaultLatched || (_bench.motor && _bench.motor != i + 1);
		// One schedule across all CAN writers. Check deadlines even when another axis owns the slot.
		const bool slot = _link[1 - i].spaced(now) && (!shadow || pair_idle);
		const auto action = link.step(now, axis.heartbeat_timestamp, axis.encoder_timestamp, idle, idle_required,
					      slot, pair_idle);
		if (action == Action::Isolate) {
			failed[i] = true;
		} else if (action == Action::Query &&
			   !transmit(Frame{make_id(configured_node(i), Command::GetMotorError), 8, {}, true})) {
			link.fail(now, ron::DriveLink::Failure::Write);
			failed[i] = true;
		}
	}

	if (failed[0] || failed[1]) {
		// Attempt the paired stop before fencing the failed link. Other axes
		// must acknowledge idle with a new heartbeat before polling resumes.
		enter_fault("ODrive communication or idle acknowledgement lost", 12);
		for (unsigned i = 0; i < AxisCount; ++i) {
			if (failed[i]) { _link[i].isolated = true; }
		}
	} else if (_revoked && !_link[0].stopping && !_link[1].stopping
		   && !_link[0].isolated && !_link[1].isolated && _state != DriverState::FaultLatched) {
		_state = DriverState::Disarmed;
	}
}

// Never refresh the cached values in place. In particular, a stop must
// reach the nodes selected at startup, even after a node parameter edit.
// Only the disarmed torque session may adopt a single tuning change.
// All other edits still pass through the full configuration interlock.
bool ODriveCAN::reload_gain(hrt_abstime now)
{
	if (!_parameter_update_sub.updated() || _config_changed || _revoked || _boot_wait
	    || _session != ron::Session::Hardware || _param_balance.get() != 1
	    || _param_control_mode.get() != int32_t(odrive_can::ControlMode::Torque)
	    || !session_disarmed()) { return false; }

	for (unsigned i = 0; i < AxisCount; ++i) {
		const auto &a = _axes[i];

		if (_link[i].isolated || _link[i].stopping || !ron::fresh(now, _link[i].answered, 220000)
		    || _detail[i].trip || _detail[i].value[0] || !a.heartbeat.healthy()
		    || a.heartbeat.axis_state != uint8_t(odrive_can::AxisState::Idle)
		    || !ron::encoder_fresh(now, a.encoder_timestamp) || !ron::finite_float(a.encoder.velocity_turns_s)
		    || fabsf(a.encoder.velocity_turns_s) >= 0.03f) { return false; }
	}

	unsigned edits = 0;
	const auto read_gain = [&edits](const auto &p, float &value) {
		if (param_get(p.handle(), &value) != 0 || !ron::finite_float(value)) { return false; }
		if (memcmp(&value, &p.reference(), sizeof(value))) { ++edits; }
		return true;
	};
	const auto read_time = [&edits](const auto &p, int32_t &value, int lo, int hi) {
		if (param_get(p.handle(), &value) != 0 || value < lo || value > hi) { return false; }
		const int32_t previous = p.get();
		if (previous < lo || previous > hi) { return false; }
		if (value != previous) { ++edits; }
		return true;
	};
	int32_t dwell, saturation, runaway;
	float kp, kd, kv, ky, trim, torque, ramp, speed, tilt, rate, hold, zone;

	if (!read_gain(_param_kp, kp) || !read_gain(_param_kd, kd) || !read_gain(_param_kv, kv)
	    || !read_gain(_param_ky, ky) || !read_gain(_param_trim, trim)
	    || !read_gain(_param_max_torque, torque) || !read_gain(_param_torque_slew, ramp)
	    || !read_gain(_param_speed_limit, speed) || !read_gain(_param_tilt, tilt)
	    || !read_gain(_param_rate_limit, rate) || !read_gain(_param_hold_p, hold)
	    || !read_gain(_param_deadzone, zone) || !read_time(_param_dwell, dwell, 250, 2000)
	    || !read_time(_param_bal_sat, saturation, 100, 2000) || !read_time(_param_bal_run, runaway, 60, 500)
	    || edits != 1
	    || kp <= 0.f || kp > 1000.f || kd <= 0.f || kd > 100.f || kv <= 0.f || kv > 100.f
	    || ky < 0.f || ky > 100.f || fabsf(trim) > 0.15f) { return false; }

	// One disarmed edit may span multiple UI increments. Never enable a zero-limit setup.
	const auto valid_limit = [](float before, float after, float maximum) {
		return before > 0.f && before <= maximum && after > 0.f && after <= maximum;
	};
	if (!valid_limit(_param_max_torque.get(), torque, 100.f)
	    || !valid_limit(_param_torque_slew.get(), ramp, 1000.f)
	    || !valid_limit(_param_speed_limit.get(), speed, 100.f)
	    || tilt < 0.1f || tilt > 0.35f
	    || rate < 0.5f || rate > 5.f
	    || hold < 0.f || hold > 1.f
	    || zone < 0.f || zone > 0.01f) { return false; }

	_param_kp.set(kp);
	_param_kd.set(kd);
	_param_kv.set(kv);
	_param_ky.set(ky);
	_param_trim.set(trim);
	_param_max_torque.set(torque);
	_param_torque_slew.set(ramp);
	_param_speed_limit.set(speed);
	_param_tilt.set(tilt);
	_param_rate_limit.set(rate);
	_param_hold_p.set(hold);
	_param_deadzone.set(zone);
	_param_dwell.set(dwell);
	_param_bal_sat.set(saturation);
	_param_bal_run.set(runaway);
	return !configuration_changed() && session_disarmed() && !_parameter_update_sub.updated();
}

bool ODriveCAN::configuration_changed()
{
	if (_config_changed || !_parameter_update_sub.updated()) { return _config_changed; }

	parameter_update_s update{};
	const auto changed = [](const auto &p) {
		auto value = p.get();
		return param_get(p.handle(), &value) != 0 || memcmp(&value, &p.reference(), sizeof(value)) != 0;
	};

	// Consume the notification before reading. A concurrent edit stays pending.
	_config_changed = !_parameter_update_sub.update(&update)
		|| changed(_param_bal_sat) || changed(_param_bal_run)
		|| changed(_param_tilt) || changed(_param_rate_limit)
		|| changed(_param_kp) || changed(_param_kd)
		|| changed(_param_kv) || changed(_param_ky)
		|| changed(_param_trim) || changed(_param_speed_limit)
		|| changed(_param_deadzone) || changed(_param_hold_p)
		|| changed(_param_radius) || changed(_param_track)
		|| changed(_param_right_sign) || changed(_param_left_sign)
		|| changed(_param_max_torque) || changed(_param_torque_slew);

	// Physical bus configuration and arming policy do not feed the simulated plant.
	if (!_config_changed && _session != ron::Session::Sim) {
		_config_changed = changed(_param_bal_shdw) || changed(_param_cg_lead)
		|| changed(_param_cg_ff) || changed(_param_cg_mode)
		|| changed(_param_cg_max) || changed(_param_cg_slew)
		|| changed(_param_cg_tmo) || changed(_param_dwell)
		|| changed(_param_balance) || changed(_param_node_right)
		|| changed(_param_node_left) || changed(_param_control_mode)
		|| changed(_param_max_velocity) || changed(_param_velocity_slew)
		|| changed(_param_command_timeout_ms) || changed(_param_heartbeat_timeout_ms)
		|| changed(_param_feedback_timeout_ms) || changed(_param_watchdog_ms);
	}

	if (_config_changed) { PX4_ERR("ODrive configuration changed, restart session"); }

	return _config_changed;
}

void ODriveCAN::monitor()
{
	if (!session_disarmed()) {
		_revoked = true;
		if (_session == ron::Session::Recover) {
			diagnostics(hrt_absolute_time(), false);
		}
		close_can();
		return;
	}
	const bool changed = configuration_changed();
	receive_frames();
	const auto stamp = hrt_absolute_time();
	service_links(stamp);
	const auto idle = static_cast<uint8_t>(odrive_can::AxisState::Idle);
	const bool both_idle = _axes[0].heartbeat.axis_state == idle && _axes[1].heartbeat.axis_state == idle;
	diagnostics(stamp, _session == ron::Session::Recover && !_link[0].isolated && !_link[1].isolated
		    && both_idle && session_disarmed()
		    && !changed && !configuration_changed());
	publish_snapshot(stamp);

	if (stamp - _last_feedback >= CommandPeriodUs) {
		_last_feedback = stamp;
		publish_feedback(stamp);
		publish_esc_status(stamp);
	}

}

void ODriveCAN::Run()
{
	if (should_exit()) {
		if (_registered) {
			_command_sub.unregisterCallback();
			_registered = false;
		}
		ScheduleClear();
		send_zero_and_idle();
		close_can();
		exit_and_cleanup(desc);
		return;
	}

	if (_session == ron::Session::Sim) {
		if (!session_disarmed() || configuration_changed()) { _revoked = true; }
		_poll.update(_fast_dma, _session, _revoked, ron_sim_dma_fast);
		__atomic_store_n(&sim_generation, _revoked ? 0u : _generation, __ATOMIC_RELEASE);
		return;
	}

	if (_revoked) {
		if (ron::can_write(_session) && _fd >= 0) {
			receive_frames();
			const auto now = hrt_absolute_time();
			if (!_boot_wait) { service_links(now); }
			if (_operator_stop) { finish_operator_stop(); }
			// Keep the controller evaluating posture with motion authority revoked.
			if (!_boot_wait && ron::recoverable_stop(_fault_id) && _state == DriverState::FaultLatched) {
				publish_snapshot(now);
			}
			diagnostics(now, false);
			report_feedback(now);
		}
		return;
	}

	if (_fd < 0 && !session_disarmed()) {
		_revoked = true;
		return;
	}

	// NuttX file descriptors are task-group local. Open the CAN character
	// device from the work queue that performs all subsequent I/O.
	if (_fd < 0) {
		if (!open_can()) {
			ScheduleOnInterval(4000, 500000);
			return;
		}
	}

	if (ron::telemetry(_session)) {
		monitor();
		return;
	}
	_tick_start = hrt_absolute_time();
	_journal = {};
	receive_frames();
	const hrt_abstime now = hrt_absolute_time();

	// A separately powered controller can boot long before the wheel drives.
	// An idle watchdog-only pair may exchange health polls and one
	// operator-confirmed clear. Motion waits for both clean acknowledgements.
	if (_boot_wait) {
		const bool disarmed = session_disarmed();
		const bool changed = configuration_changed();
		const auto idle = uint8_t(odrive_can::AxisState::Idle);
		const bool ready = axes_ready(now) && !_detail[0].trip && !_detail[1].trip
				   && _axes[0].heartbeat.axis_state == idle && _axes[1].heartbeat.axis_state == idle
				   && ron::encoder_fresh(now, _axes[0].encoder_timestamp)
				   && ron::encoder_fresh(now, _axes[1].encoder_timestamp);

		if (!disarmed || changed) {
			_revoked = true;
			_fault_id = 1;
		}

		bool waiting = false;

		if (!_revoked && watchdog_pair(now, &waiting)) {
			_boot_poll = true;
			service_links(now);

			// Do not reuse health replies, telemetry or a queued operator
			// request from before an interruption. Keep CAN deadlines intact.
			if (_boot_gap && _link[0].requested > _boot_gap && _link[1].requested > _boot_gap
			    && _axes[0].heartbeat_timestamp > _boot_gap && _axes[1].heartbeat_timestamp > _boot_gap
			    && _axes[0].encoder_timestamp > _boot_gap && _axes[1].encoder_timestamp > _boot_gap
			    && _link[0].confirmed(now) && _link[1].confirmed(now)) {
				_boot_gap = 0;
			}

			diagnostics(now, !_boot_gap && !_revoked && !_link[0].isolated && !_link[1].isolated);
			report_feedback(now);
			return;
		}

		if (_boot_poll && waiting) {
			_boot_gap = now;
			_pending_clear = {};

			if (_diag.clear_ready) { _diag.timestamp = 0; }

			diagnostics(now, false);
			report_feedback(now);
			return;
		}

		if (_boot_poll && (!ready || _clear.result != 2)) {
			_revoked = true;
			_fault_id = 3;
		}

		if (_revoked || !ready) {
			diagnostics(now, false);
			report_feedback(now);
			return;
		}

		_boot_poll = false;
		_boot_wait = false;
	}

	service_links(now);
	if (_revoked) {
		diagnostics(now, false);
		return;
	}
	service_motion();
}

void ODriveCAN::report_feedback(hrt_abstime now)
{
	if (now - _last_feedback >= CommandPeriodUs) {
		_last_feedback = now;
		publish_feedback(now);
		publish_esc_status(now);
	}

}

int ODriveCAN::print_status()
{
	ModuleBase::print_status();
	if (_boot_wait) { PX4_INFO("boot: %s", _boot_poll ? "watchdog recovery" : "waiting for idle pair"); }
	if (_config_changed) { PX4_INFO("configuration changed: restart required"); }
	PX4_INFO("session %u revoked %d sim generation %u", static_cast<unsigned>(_session), static_cast<int>(_revoked), static_cast<unsigned>(ron_sim_generation()));
	if (_session == ron::Session::Sim) {
		PX4_INFO("serial DMA poll %u us", _fast_dma && !_revoked ? 500u : 1000u);
		return PX4_OK;
	}
	PX4_INFO("CAN isolated R/L %d %d", (int)_link[0].isolated, (int)_link[1].isolated);
	for (unsigned i = 0; i < AxisCount; ++i) {
		const auto &l = _link[i];
		PX4_INFO("axis %u health replies %" PRIu32 " retries %" PRIu32 " isolation %s", i, l.replies, l.retries, l.reason());
		PX4_INFO("axis %u missed/attempted burst %" PRIu32 "/%" PRIu32 " gap %" PRIu32 "/%" PRIu32 " other %" PRIu32 "/%" PRIu32,
			 i, l.misses[0], l.attempts[0], l.misses[1], l.attempts[1], l.misses[2], l.attempts[2]);
	}
	PX4_INFO("bench motor %u phase %u stop %u", _bench.motor, _bench.phase, _bench.stop);
	const char *state = "unknown";

	switch (_state) {
	case DriverState::Disarmed: state = "disarmed"; break;
	case DriverState::WaitingForClosedLoop: state = "waiting for closed loop"; break;
	case DriverState::Active: state = "active"; break;
	case DriverState::FaultLatched: state = "FAULT LATCHED"; break;
	}

	PX4_INFO("state: %s, reason: %s", state, _fault_reason);
	PX4_INFO("CAN baud: %" PRIu32 ", RX frames: %" PRIu32, _can_baud, _rx_frame_count);
	PX4_INFO("TX errors: %" PRIu32 " (write %" PRIu32 ", errno %d)",
		 _tx_error_count, _tx_write_error_count, _last_tx_errno);
	PX4_INFO("last write: %ld", (long)_last_write_result);

	for (unsigned i = 0; i < AxisCount; ++i) {
		PX4_INFO("axis %u node %u: state %u error 0x%08" PRIx32 ", heartbeat %" PRIu64 " us ago",
			 i, configured_node(i), _axes[i].heartbeat.axis_state, _axes[i].heartbeat.axis_error,
			 _axes[i].heartbeat_timestamp ? hrt_elapsed_time(&_axes[i].heartbeat_timestamp) : 0);

	}

	PX4_INFO("balance target 250 Hz, peak interval %" PRIu64 " us", _peak_interval);
	PX4_INFO("encoder R/L %.3f %.3f turns/s, age %" PRIu64 " %" PRIu64 " us",
		 (double)_axes[0].encoder.velocity_turns_s, (double)_axes[1].encoder.velocity_turns_s,
		 hrt_elapsed_time(&_axes[0].encoder_timestamp), hrt_elapsed_time(&_axes[1].encoder_timestamp));
	const auto now = hrt_absolute_time();
	const uint64_t link_age = uint64_t(_param_feedback_timeout_ms.get()) * 1000;
	for (unsigned i = 0; i < AxisCount; ++i) {
		const auto stamp = _axes[i].encoder_timestamp;
		PX4_INFO("encoder %u link %s, control %s", i, ron::fresh(now, stamp, link_age) ? "fresh" : "stale",
			 ron::encoder_fresh(now, stamp) ? "fresh" : "stale");
	}
	PX4_INFO("balance enabled %d, applied R/L %.3f %.3f %s", (int)_param_balance.get(),
		 (double)_axes[0].applied_setpoint, (double)_axes[1].applied_setpoint,
		 _param_balance.get() ? "Nm" : "turns/s");
	return PX4_OK;
}

int ODriveCAN::task_spawn(int argc, char *argv[])
{
	const bool boot = argc == 3 && !strcmp(argv[1], "boot") && !strcmp(argv[2], "confirm");
	const auto session = boot ? ron::Session::Hardware : ron::select_session(argc, argv);
	if (session == ron::Session::Off) {
		print_usage("explicit session required");
		return PX4_ERROR;
	}
	auto *instance = new ODriveCAN();

	if (instance) {
		instance->_session = session;
		instance->_boot_wait = boot;
		instance->_fast_dma = ron::fast_sim_requested(argc, argv);
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init() == PX4_OK) {
			return PX4_OK;
		}
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;
	return PX4_ERROR;
}

int ODriveCAN::custom_command(int argc, char *argv[])
{
	if (argc == 1 && !strcmp(argv[0], "details")) {
		auto *driver = static_cast<ODriveCAN *>(desc.object.load());
		if (!driver || (driver->_session != ron::Session::Query && driver->_session != ron::Session::Recover)) {
			return PX4_ERROR;
		}
		__atomic_store_n(&driver->_details_requested, true, __ATOMIC_RELEASE);
		return PX4_OK;
	}
	return print_usage("unknown command");
}

int ODriveCAN::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Safe two-axis actuator output driver for ODrive v3.6 hardware running legacy
ODrive firmware 0.5.6 CANSimple. It requires cyclic Heartbeat (0x01) and
Get_Encoder_Estimates (0x09) messages from both configured node IDs.

The ODrive watchdog must be enabled and persisted over USB before use. The
ODRV_WDOG_MS parameter is a safety acknowledgement and must match the ODrive
watchdog timeout; CANSimple 0.5.6 cannot read or configure that value.

Normal stop and PX4 failsafe behavior sends zero followed by AXIS_STATE_IDLE.
Communication or health failures latch until PX4 is disarmed. Use
start recover confirm for an explicit idle-only clear, or use PX4 actuator tests on the disarmed hardware output.
)DESCR_STR");
	PRINT_MODULE_USAGE_NAME("odrive_can", "driver");
	PRINT_MODULE_USAGE_COMMAND_DESCR("details", "Request one idle diagnostic snapshot in query or recovery");
	PRINT_MODULE_USAGE_COMMAND_DESCR("start", "monitor | query | recover confirm | sim [fast-dma] | shadow | hardware confirm | boot confirm");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return PX4_OK;
}

extern "C" __EXPORT int odrive_can_main(int argc, char *argv[])
{
	return ModuleBase::main(ODriveCAN::desc, argc, argv);
}
