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

#include <cerrno>
#include "DiagnosticRequest.hpp"
#include <cmath>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <nuttx/can/can.h>
#include <px4_platform_common/log.h>

using namespace time_literals;

#ifdef RON_UNIFIED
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
#endif

extern "C" int can_devinit(void);

ModuleBase::Descriptor ODriveCAN::desc{task_spawn, custom_command, print_usage};

ODriveCAN::ODriveCAN() :
	OutputModuleInterface(MODULE_NAME, px4::wq_configurations::hp_default)
{
	_mixing_output.setMaxTopicUpdateRate(CommandPeriodUs);
}

ODriveCAN::~ODriveCAN()
{
#ifdef RON_UNIFIED
	__atomic_store_n(&sim_generation, 0u, __ATOMIC_RELEASE);
	_poll.update(false, _session, true, ron_sim_dma_fast);
#endif
#ifdef RON_UNIFIED
	if (_registered) { _command_sub.unregisterCallback(); }
#endif
	_mixing_output.unregister();
	send_zero_and_idle();
	close_can();
}

int ODriveCAN::init()
{
#ifdef RON_BALANCE
	// Ignore retained parameter notifications from before this session.
	parameter_update_s previous{};
	_parameter_update_sub.copy(&previous);
	updateParams();
#ifdef RON_UNIFIED
	if (_param_node_right.get() < 0 || _param_node_right.get() >= 63
	    || _param_node_left.get() < 0 || _param_node_left.get() >= 63
	    || _param_node_right.get() == _param_node_left.get()) {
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

		if (!_registered) { return PX4_ERROR; }
	}

	if (_session == ron::Session::Sim) {
		_generation = ++next_generation;
		if (!_generation) { _generation = ++next_generation; }
	}
#endif
	ScheduleOnInterval(4000);
#else
	updateParams();
	ScheduleOnInterval(CommandPeriodUs);
#endif
	return PX4_OK;
}

bool ODriveCAN::open_can()
{
#ifdef RON_UNIFIED
	if (_session != ron::Session::Shadow && !ron::telemetry(_session) && !ron::can_write(_session)) { return false; }
#endif
	if (can_devinit() != PX4_OK && errno != EEXIST) {
		PX4_ERR("CAN device initialization failed (%d)", errno);
		return false;
	}

	// NuttX can_write reads the per-open reader's msgalign. Only opens
	// with read access initialize that state. Share one handle for RX/TX.
#ifdef RON_UNIFIED
	const int access = (ron::can_write(_session) || ron::telemetry(_session)) ? O_RDWR : O_RDONLY;
	_fd = ::open("/dev/can0", access | O_NONBLOCK);
#else
	_fd = ::open("/dev/can0", O_RDWR | O_NONBLOCK);
#endif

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
#ifdef RON_BALANCE
			++_diag.rx_errors;
#endif
			break;
		}

		if (message.cm_hdr.ch_rtr || message.cm_hdr.ch_id > 0x7ff || message.cm_hdr.ch_dlc > 8
		    || count < static_cast<ssize_t>(CAN_MSGLEN(message.cm_hdr.ch_dlc))) {
#ifdef RON_BALANCE
			++_diag.rx_errors;
#endif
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
#ifdef RON_BALANCE
		if (motion == odrive_can::MotionFrame::Heartbeat) {
			_detail[axis_index].heartbeat(now, axis.heartbeat);
		}
#endif
		if (motion != odrive_can::MotionFrame::Other) { continue; }

		if (odrive_can::parse_bus_voltage_current(frame, axis.bus)) {
			if (PX4_ISFINITE(axis.bus.voltage_v)) {
				axis.bus_timestamp = now;

			} else {
				axis.bus_timestamp = 0;
			}

#ifdef RON_BALANCE
		} else {
			const bool detail = _detail[axis_index].receive(now, frame);
#ifdef RON_UNIFIED
			if (detail && odrive_can::command(frame.id) == odrive_can::Command::GetMotorError) {
				_link[axis_index].reply(now);
			}
#else
			(void)detail;
#endif
#endif
		}
	}
}

void ODriveCAN::publish_battery(hrt_abstime now)
{
	// Both controllers report the same DC bus; average valid reports to avoid
	// publishing duplicate battery instances for the two axes.
	float voltage_sum = 0.f;
	float current_sum = 0.f;
	unsigned count = 0;
	unsigned current_count = 0;
	const hrt_abstime timeout = 500'000;
	for (const Axis &axis : _axes) {
		if (axis.bus_timestamp != 0 && now - axis.bus_timestamp <= timeout) {
			voltage_sum += axis.bus.voltage_v;
			if (PX4_ISFINITE(axis.bus.current_a)) {
				current_sum += axis.bus.current_a;
				++current_count;
			}
			++count;
		}
	}
	if (count > 0) {
		_battery.setConnected(true);
		_battery.updateVoltage(voltage_sum / count);

		if (current_count > 0) {
			_battery.updateCurrent(current_sum / current_count);
		}
		_battery.updateAndPublishBatteryStatus(now);
	} else {
		_battery.setConnected(false);
	}
}

bool ODriveCAN::transmit(const odrive_can::Frame &frame)
{
#ifdef RON_UNIFIED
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

	if (!ron::can_write(_session)) {
		const auto right = configured_node(0);
		const auto left = configured_node(1);
		const bool recovery = _session == ron::Session::Recover;
		const bool query = (_session == ron::Session::Query || recovery)
				   && ron::diagnostic_request(frame, right, left);
		const auto node = odrive_can::node_id(frame.id);
		const bool clear = recovery && _clear_window && !_config_changed && !_parameter_update_sub.updated() && !frame.remote_request && frame.length == 0
				   && node == right && right != left && left < 63
				   && odrive_can::command(frame.id) == odrive_can::Command::ClearErrors;

		if (_revoked || (!query && !clear)) { return false; }
	}
#endif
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
#ifdef RON_BALANCE
	_journal.record(odrive_can::node_id(frame.id) == configured_node(0) ? 0 : 1, frame,
			count == static_cast<ssize_t>(length));
#endif

	if (count != static_cast<ssize_t>(length)) {
		++_tx_error_count;
		++_tx_write_error_count;
		_last_tx_errno = count < 0 ? errno : 0;
		return false;
	}

#ifdef RON_BALANCE
	++_diag.tx_frames;
#endif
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
#ifdef RON_UNIFIED
	if (!ron::can_write(_session) || _revoked) { return false; }
#endif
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
#ifdef RON_UNIFIED
		stop_once();
#else
		send_zero_and_idle();
#endif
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

bool ODriveCAN::updateOutputs(float outputs[MAX_ACTUATORS], unsigned num_outputs,
			      unsigned num_control_groups_updated)
{
#ifdef RON_BALANCE
	// Bench requests are handled separately. No ordinary mixer output here.
	return false;
#else
	const hrt_abstime now = hrt_absolute_time();
	const actuator_armed_s &armed = _mixing_output.armed();
	const bool actuator_test = _mixing_output.isActuatorTestRunning();
	const bool motion_allowed = (armed.armed || actuator_test) && !armed.lockdown && !armed.kill && !armed.termination;

	// Actuator test values are supplied by MixingOutput rather than an actuator
	// control-group subscription. The test subsystem owns its own command
	// timeout, so consider the command fresh only while test mode is active.
	if (num_control_groups_updated > 0 || actuator_test) {
		_last_control_update = now;
	}

	if (!motion_allowed) {
		if (_state != DriverState::Disarmed || now - _last_idle_command >= IdleRepeatUs) {
			send_zero_and_idle();
		}

		_state = DriverState::Disarmed;
		strncpy(_fault_reason, "none", sizeof(_fault_reason));
		_last_output_update = now;
		return true;
	}

	if (num_outputs < 2 || !PX4_ISFINITE(outputs[0]) || !PX4_ISFINITE(outputs[1])) {
		enter_fault("invalid wheel outputs");
		return true;
	}

	return drive(now, outputs[0], outputs[1]);
#endif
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
#ifdef RON_UNIFIED
		if (!_link[0].motion_ready(now) || !_link[1].motion_ready(now)) {
			enter_fault("unconfirmed drive link", 12);
			return true;
		}
#endif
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

#ifdef RON_BALANCE
	// Rust already applied torque and slew limits in physical units.
	const float right = right_input;
	const float left = left_input;
#else
	const float normalized_right = math::constrain((right_input - 1000.f) / 1000.f, -1.f, 1.f);
	const float normalized_left = math::constrain((left_input - 1000.f) / 1000.f, -1.f, 1.f);
	const bool velocity_mode = _param_control_mode.get() == static_cast<int32_t>(odrive_can::ControlMode::Velocity);
	const float limit = velocity_mode ? _param_max_velocity.get() : _param_max_torque.get();
	const float rate = velocity_mode ? _param_velocity_slew.get() : _param_torque_slew.get();
	const float right = slew(0, normalized_right * limit, rate, now);
	const float left = slew(1, normalized_left * limit, rate, now);
#endif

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
#ifdef RON_BALANCE
		sign = i == 0 ? _param_right_sign.get() : _param_left_sign.get();
		if (sign != 1 && sign != -1) { return; }
#endif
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
#ifdef RON_BALANCE
		status.esc[i].esc_errorcount = _detail[i].count;
#else
		status.esc[i].esc_errorcount = _axes[i].heartbeat.axis_error;
#endif
		status.esc[i].esc_rpm = static_cast<int32_t>(lroundf(_axes[i].encoder.velocity_turns_s * 60.f));
		status.esc[i].esc_state = _axes[i].heartbeat.axis_state;
		status.esc[i].actuator_function = esc_report_s::ACTUATOR_FUNCTION_MOTOR1 + i;

		if (!_axes[i].heartbeat.healthy()) {
			status.esc[i].failures = 1u << esc_report_s::FAILURE_GENERIC;
		}
	}

	_esc_status_pub.publish(status);
}

#ifdef RON_UNIFIED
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

void ODriveCAN::service_links(hrt_abstime now)
{
	using namespace odrive_can;
	using Action = ron::DriveLink::Action;
	if (_fd < 0 || !(ron::can_write(_session) || _session == ron::Session::Query
			 || _session == ron::Session::Recover)) { return; }

	bool failed[AxisCount]{};
	bool pair_idle = _state == DriverState::Disarmed || _state == DriverState::FaultLatched;
	for (unsigned i = 0; i < AxisCount; ++i) {
		pair_idle &= !_link[i].isolated && !_link[i].stopping
			     && _axes[i].heartbeat.axis_state == uint8_t(AxisState::Idle)
			     && ron::fresh(now, _axes[i].heartbeat_timestamp, ron::DriveLink::IdleUs)
			     && ron::fresh(now, _axes[i].encoder_timestamp, 30000);
	}
	for (unsigned i = 0; i < AxisCount; ++i) {
		auto &link = _link[i];
		const auto &axis = _axes[i];
		const bool idle = axis.heartbeat.axis_state == static_cast<uint8_t>(AxisState::Idle);
		const bool idle_required = _revoked || _state == DriverState::Disarmed
					   || _state == DriverState::FaultLatched || (_bench.motor && _bench.motor != i + 1);
		// One schedule across all CAN writers. Check deadlines even when another axis owns the slot.
		const bool slot = _link[1 - i].spaced(now);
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
			  || changed(_param_bal_shdw) || changed(_param_bal_sat)
			  || changed(_param_bal_run) || changed(_param_cg_lead)
			  || changed(_param_cg_ff) || changed(_param_ext_v)
			  || changed(_param_ext_y) || changed(_param_cg_mode)
			  || changed(_param_cg_max) || changed(_param_cg_slew)
			  || changed(_param_cg_tmo) || changed(_param_tilt)
			  || changed(_param_rate_limit) || changed(_param_dwell)
			  || changed(_param_balance) || changed(_param_kp)
			  || changed(_param_kd) || changed(_param_kv)
			  || changed(_param_ky) || changed(_param_trim)
			  || changed(_param_speed_limit) || changed(_param_radius)
			  || changed(_param_track) || changed(_param_right_sign)
			  || changed(_param_left_sign) || changed(_param_node_right)
			  || changed(_param_node_left) || changed(_param_control_mode)
			  || changed(_param_max_velocity) || changed(_param_max_torque)
			  || changed(_param_velocity_slew) || changed(_param_torque_slew)
			  || changed(_param_command_timeout_ms) || changed(_param_heartbeat_timeout_ms)
			  || changed(_param_feedback_timeout_ms) || changed(_param_watchdog_ms);

	if (_config_changed) { PX4_ERR("ODrive configuration changed, restart session"); }

	return _config_changed;
}

void ODriveCAN::monitor()
{
	if (!session_disarmed()) {
		_revoked = true;
#ifdef RON_BALANCE
		if (_session == ron::Session::Recover) {
			diagnostics(hrt_absolute_time(), false);
		}
#endif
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
		publish_battery(stamp);
	}

}
#endif

void ODriveCAN::Run()
{
	if (should_exit()) {
#ifdef RON_UNIFIED
		if (_registered) {
			_command_sub.unregisterCallback();
			_registered = false;
		}
#endif
		ScheduleClear();
		_mixing_output.unregister();
		send_zero_and_idle();
		close_can();
		exit_and_cleanup(desc);
		return;
	}

#ifdef RON_UNIFIED
	if (_session == ron::Session::Sim) {
		if (!session_disarmed()) { _revoked = true; }
		_poll.update(_fast_dma, _session, _revoked, ron_sim_dma_fast);
		__atomic_store_n(&sim_generation, _revoked ? 0u : _generation, __ATOMIC_RELEASE);
		return;
	}

	if (_revoked) {
		if (ron::can_write(_session) && _fd >= 0) {
			receive_frames();
			const auto now = hrt_absolute_time();
			service_links(now);
			diagnostics(now, false);
			report_feedback(now, false);
		}
		return;
	}

	if (_fd < 0 && !session_disarmed()) {
		_revoked = true;
		return;
	}
#endif

	// NuttX file descriptors are task-group local. Open the CAN character
	// device from the work queue that performs all subsequent I/O.
	if (_fd < 0) {
		if (!open_can()) {
#ifdef RON_BALANCE
			ScheduleOnInterval(4000, 500000);
#else
			ScheduleDelayed(500_ms);
#endif
			return;
		}
	}

#ifdef RON_BALANCE
#ifdef RON_UNIFIED
	if (ron::telemetry(_session)) {
		monitor();
		return;
	}
#endif
	_tick_start = hrt_absolute_time();
	_journal = {};
#endif
	receive_frames();
	const hrt_abstime now = hrt_absolute_time();
#ifdef RON_BALANCE
#ifdef RON_UNIFIED
	service_links(now);
	if (_revoked) {
		diagnostics(now, false);
		return;
	}
	service_motion(now);
#else
	balance();
	update_odometry();
	report_feedback(now, _state == DriverState::Active && _last_control_update == _balance_tick);
#endif
#else
	const bool poll_bus = true;
	if (poll_bus && now - _last_battery_request >= BatteryRequestPeriodUs) {
		transmit(odrive_can::get_bus_voltage_current(configured_node(0)));
		transmit(odrive_can::get_bus_voltage_current(configured_node(1)));
		_last_battery_request = now;
	}
	publish_feedback(now);
	publish_esc_status(now);
	publish_battery(now);
	_mixing_output.update();

	if (_parameter_update_sub.updated() && !_mixing_output.armed().armed) {
		parameter_update_s update{};
		_parameter_update_sub.copy(&update);
		updateParams();
	}

	_mixing_output.updateSubscriptions(false);
#endif
}

#ifdef RON_BALANCE
void ODriveCAN::report_feedback(hrt_abstime now, bool poll_bus)
{
#ifdef RON_UNIFIED
	if (poll_bus && now - _last_battery_request >= BatteryRequestPeriodUs / 2
	    && _link[0].confirmed(now) && _link[1].confirmed(now)
	    && _link[0].spaced(now) && _link[1].spaced(now)) {
		transmit(odrive_can::get_bus_voltage_current(configured_node(_battery_axis)));
		_battery_axis ^= 1;
		_last_battery_request = now;
	}
#else
	if (poll_bus && now - _last_battery_request >= BatteryRequestPeriodUs) {
		transmit(odrive_can::get_bus_voltage_current(configured_node(0)));
		transmit(odrive_can::get_bus_voltage_current(configured_node(1)));
		_last_battery_request = now;
	}
#endif

	if (now - _last_feedback >= CommandPeriodUs) {
		_last_feedback = now;
		publish_feedback(now);
		publish_esc_status(now);
		publish_battery(now);
	}

}
#endif

int ODriveCAN::print_status()
{
	ModuleBase::print_status();
#ifdef RON_UNIFIED
	if (_config_changed) { PX4_INFO("configuration changed: restart required"); }
	PX4_INFO("session %u revoked %d sim generation %u", static_cast<unsigned>(_session), static_cast<int>(_revoked), static_cast<unsigned>(ron_sim_generation()));
	if (_session == ron::Session::Sim) {
		PX4_INFO("serial DMA poll %u us", _fast_dma && !_revoked ? 500u : 1000u);
		return PX4_OK;
	}
#endif
#ifdef RON_BALANCE
#ifdef RON_UNIFIED
	PX4_INFO("CAN isolated R/L %d %d", (int)_link[0].isolated, (int)_link[1].isolated);
	for (unsigned i = 0; i < AxisCount; ++i) {
		const auto &l = _link[i];
		PX4_INFO("axis %u health replies %" PRIu32 " retries %" PRIu32 " isolation %s", i, l.replies, l.retries, l.reason());
		PX4_INFO("axis %u missed/attempted burst %" PRIu32 "/%" PRIu32 " gap %" PRIu32 "/%" PRIu32 " other %" PRIu32 "/%" PRIu32,
			 i, l.misses[0], l.attempts[0], l.misses[1], l.attempts[1], l.misses[2], l.attempts[2]);
	}
#endif
	PX4_INFO("bench motor %u phase %u stop %u", _bench.motor, _bench.phase, _bench.stop);
#endif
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
		PX4_INFO("axis %u bus: %.2f V, %.2f A, response %" PRIu64 " us ago", i,
			 (double)_axes[i].bus.voltage_v, (double)_axes[i].bus.current_a,
			 _axes[i].bus_timestamp ? hrt_elapsed_time(&_axes[i].bus_timestamp) : 0);
	}

#ifdef RON_BALANCE
	PX4_INFO("balance target 250 Hz, peak interval %" PRIu64 " us", _peak_interval);
	PX4_INFO("encoder R/L %.3f %.3f turns/s, age %" PRIu64 " %" PRIu64 " us",
		 (double)_axes[0].encoder.velocity_turns_s, (double)_axes[1].encoder.velocity_turns_s,
		 hrt_elapsed_time(&_axes[0].encoder_timestamp), hrt_elapsed_time(&_axes[1].encoder_timestamp));
	PX4_INFO("balance enabled %d, applied R/L %.3f %.3f Nm", (int)_param_balance.get(),
		 (double)_axes[0].applied_setpoint, (double)_axes[1].applied_setpoint);
#else
	_mixing_output.printStatus();
#endif
	return PX4_OK;
}

int ODriveCAN::task_spawn(int argc, char *argv[])
{
#ifdef RON_BALANCE
#ifdef RON_UNIFIED
	const auto session = ron::select_session(argc, argv);
	if (session == ron::Session::Off) {
		print_usage("explicit session required");
		return PX4_ERROR;
	}
#else
	uint8_t motor = 0;
	if (argc == 2 && !strcmp(argv[1], "bench-right")) { motor = 1; }
	else if (argc == 2 && !strcmp(argv[1], "bench-left")) { motor = 2; }
	else if (argc != 1) { return PX4_ERROR; }
#endif
#endif
	auto *instance = new ODriveCAN();

	if (instance) {
#ifdef RON_BALANCE
#ifdef RON_UNIFIED
		instance->_session = session;
		instance->_fast_dma = ron::fast_sim_requested(argc, argv);
#else
		instance->_bench.motor = motor;
		instance->_bench.opened = hrt_absolute_time();
#endif
#endif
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
#ifdef RON_UNIFIED
	if (argc == 1 && !strcmp(argv[0], "details")) {
		auto *driver = static_cast<ODriveCAN *>(desc.object.load());
		if (!driver || (driver->_session != ron::Session::Query && driver->_session != ron::Session::Recover)) {
			return PX4_ERROR;
		}
		__atomic_store_n(&driver->_details_requested, true, __ATOMIC_RELEASE);
		return PX4_OK;
	}
#endif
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
Communication or health failures latch until PX4 is disarmed. Balance builds require explicit
start recover confirm for an explicit idle-only clear, or use PX4 actuator tests on the disarmed hardware output.
)DESCR_STR");
	PRINT_MODULE_USAGE_NAME("odrive_can", "driver");
#ifdef RON_UNIFIED
	PRINT_MODULE_USAGE_COMMAND_DESCR("details", "Request one idle diagnostic snapshot in query or recovery");
	PRINT_MODULE_USAGE_COMMAND_DESCR("start", "monitor | query | recover confirm | sim [fast-dma] | shadow | hardware confirm");
#else
	PRINT_MODULE_USAGE_COMMAND("start");
#endif
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return PX4_OK;
}

extern "C" __EXPORT int odrive_can_main(int argc, char *argv[])
{
	return ModuleBase::main(ODriveCAN::desc, argc, argv);
}
