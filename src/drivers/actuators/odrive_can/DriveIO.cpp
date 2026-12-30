#include "ODriveCAN.hpp"
#include "DriveContract.hpp"

void ODriveCAN::publish_snapshot(hrt_abstime now)
{
	ron_drive_feedback_s w{};
	w.timestamp = now;
	w.session = _session_id;
	w.mode = uint8_t(_session);
	w.state = uint8_t(_state);
	w.fault = _fault_id;
	w.configured = configuration_valid();
	w.ready = axes_ready(now) && !_detail[0].trip && !_detail[1].trip;
	w.both_idle = true;
	if (_session == ron::Session::Hardware) {
		w.command_mode = uint8_t(_param_balance.get() ? odrive_can::ControlMode::Torque : odrive_can::ControlMode::Velocity);
	}
	for (unsigned i = 0; i < AxisCount; ++i) {
		w.encoder_us[i] = _axes[i].encoder_timestamp;
		w.turns[i] = _axes[i].encoder.position_turns;
		w.turns_s[i] = _axes[i].encoder.velocity_turns_s;
		w.position_velocity[i] = _velocity_log[i].update(now, w.encoder_us[i], w.turns[i]);
		if (w.command_mode == uint8_t(odrive_can::ControlMode::Torque)) { w.applied_nm[i] = _axes[i].applied_setpoint; }
		if (w.command_mode == uint8_t(odrive_can::ControlMode::Velocity)) { w.applied_turns_s[i] = _axes[i].applied_setpoint; }
		w.direction[i] = i ? _param_left_sign.get() : _param_right_sign.get();
		w.both_idle &= _axes[i].heartbeat.axis_state == uint8_t(odrive_can::AxisState::Idle);
	}
	_feedback_pub.publish(w);
}

void ODriveCAN::finish_operator_stop()
{
	actuator_armed_s a{};
	vehicle_status_s s{};
	_armed_sub.copy(&a);
	_status_sub.copy(&s);
	const auto now = hrt_absolute_time();
	if (_fault_id || _state == DriverState::FaultLatched) {
		_operator_stop = false;
		return;
	}
	if (!ron::disarmed(now, a, s) || s.failsafe
	    || s.latest_disarming_reason != vehicle_status_s::ARM_DISARM_REASON_COMMAND_EXTERNAL
	    || (s.nav_state != vehicle_status_s::NAVIGATION_STATE_MANUAL
		&& s.nav_state != vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER)
	    || configuration_changed() || !ron::fresh(now, _last_idle_command, ron::DriveLink::IdleUs)) {
		_operator_stop = false;
		enter_fault("disarm not confirmed", 1);
		return;
	}
	for (unsigned i = 0; i < AxisCount; ++i) {
		const auto &axis = _axes[i];
		if (_link[i].isolated || _link[i].failed_at || _detail[i].trip || !axis.heartbeat.healthy()
		    || !ron::encoder_fresh(now, axis.encoder_timestamp)) {
			_operator_stop = false;
			enter_fault("disarm feedback lost", 12);
			return;
		}
	}
	for (unsigned i = 0; i < AxisCount; ++i) {
		const auto &axis = _axes[i];
		if (_link[i].stopping || axis.heartbeat_timestamp <= _last_idle_command
		    || axis.encoder_timestamp <= _last_idle_command
		    || axis.heartbeat.axis_state != uint8_t(odrive_can::AxisState::Idle)) { return; }
	}
	if (_state != DriverState::Disarmed || !axes_ready(now)) { return; }
	_operator_stop = false;
	restart_disarmed(now);
}

void ODriveCAN::service_motion()
{
	// The rate controller can preempt this queue during CAN processing.
	// Sample time after copying inputs so a new command cannot appear future-dated.
	const bool bench_session = _session == ron::Session::Hardware && !_param_balance.get();
	ron_drive_command_s cmd{};
	const bool received = !bench_session && _command_sub.update(&cmd) && cmd.session == _session_id;
	actuator_armed_s armed{};
	vehicle_status_s status{};
	_armed_sub.copy(&armed);
	_status_sub.copy(&status);
	const hrt_abstime now = hrt_absolute_time();
	const bool idle = _state == DriverState::Disarmed;
	const auto gate = ron::gate(now, armed, status, _saw_disarm, idle, _state == DriverState::FaultLatched,
				    _state == DriverState::Active && _session == ron::Session::Hardware);
	const bool disarmed = ron::disarmed(now, armed, status);
	if (disarmed) { _saw_disarm = true; }
	const bool transient = _detail[0].trip || _detail[1].trip;
	if (bench_session) {
		const auto elapsed = now - _balance_tick;
		_balance_tick = now;
		bench(now, disarmed && ron::test_allowed(armed, status), transient, elapsed);
		ron_balance_trace_s t{};
		t.timestamp = now;
		t.interval_us = elapsed == now ? 0 : elapsed;
		t.phase = 7;
		t.right_speed = _axes[0].encoder.velocity_turns_s * _param_right_sign.get();
		t.left_speed = _axes[1].encoder.velocity_turns_s * _param_left_sign.get();
		t.fault = _fault_id;
		log_outputs(now, t);
		diagnostics(now, false);
		publish_snapshot(now);
		report_feedback(now);
		return;
	}

	if (!_first_feedback) { _first_feedback = now; }
	const bool shadow = _session == ron::Session::Shadow;
	const bool healthy = !transient && axes_ready(now) && ron::encoder_fresh(now, _axes[0].encoder_timestamp)
			     && ron::encoder_fresh(now, _axes[1].encoder_timestamp);
	const bool current = received && ron::current_command(cmd, now, _session_id, _last_command, uint8_t(_state), gate);
	const auto previous_stamp = _last_command;
	const auto age = now - (_last_command ? _last_command : _first_feedback);
	if (disarmed && idle && healthy && gate == ron::Gate::Disarmed && !shadow
	    && (!received || (current && !cmd.authorized && !cmd.fault))
	    && age <= (_last_command ? 8000u : 12000u) && reload_gain(now)) {
		restart_disarmed(now);
		return;
	}

	// Stop immediately even if Commander is between publications. No
	// motion commands are consumed again until a new disarmed session.
	if (_session == ron::Session::Hardware && _param_balance.get() == 1 && !_revoked && !_fault_id
	    && (_state == DriverState::Active || _state == DriverState::WaitingForClosedLoop)
	    && healthy && configuration_valid() && !configuration_changed()
	    && ron::fresh(now, _last_control_update, 8000) && age <= 8000
	    && (!received || !cmd.fault) && ron::operator_stop_edge(now, armed, status)) {
		_operator_stop = send_zero_and_idle();
		_revoked = true;
		for (auto &link : _link) { link.expect_idle(_last_idle_command); }
		if (!_operator_stop) { enter_fault("disarm write failed", 12); }
		diagnostics(now, false);
		report_feedback(now);
		return;
	}

	if ((!disarmed && _clear.sent && _clear.result != 2) || configuration_changed() || (shadow && !disarmed) || gate == ron::Gate::Fault
	    || (gate == ron::Gate::Disarmed && (!disarmed || !idle))) {
		// Only classify the transition out of active balance. A historical
		// disarm reason cannot make a later authority failure recoverable.
		const bool timeout = disarmed && gate == ron::Gate::Disarmed && healthy && !configuration_changed()
				     && _state == DriverState::Active && _session == ron::Session::Hardware
				     && ron::fresh(now, _last_control_update, 8000) && ron::fresh(now, status.timestamp, 20000)
				     && ron::preflight_disarm(armed, status);
		enter_fault(timeout ? "preflight timeout" : "authority changed", timeout ? ron::PreflightDisarm : 1);
	} else if (!idle && !healthy) {
		enter_fault("wheel feedback lost", 3);
	} else if ((received && !current) || age > (_last_command ? 8000u : 12000u)) {
		enter_fault("controller pipeline timeout", 11);
	} else if (current) {
		if (_last_command && now - _last_command > _peak_interval) { _peak_interval = now - _last_command; }
		_last_command = cmd.timestamp;
		if (cmd.fault) {
			enter_fault("controller inhibit", cmd.fault == ron::PreflightDisarm ? 11 : cmd.fault);
		} else if (gate == ron::Gate::Run && _state == DriverState::Active && cmd.timestamp < status.nav_state_timestamp) {
			// A pending mixer result can straddle Manual/Hold. Do not apply it
			// or let it extend the existing controller deadline.
			_last_command = previous_stamp;
		} else if (gate == ron::Gate::Run) {
			if (_session != ron::Session::Hardware || !healthy || !configuration_valid()
			    || _param_control_mode.get() != int32_t(odrive_can::ControlMode::Torque)
			    || !ron::safe_torque(cmd, now, _axes[0].applied_setpoint, _axes[1].applied_setpoint,
						_param_max_torque.get(), _param_torque_slew.get(), _state == DriverState::Active)) {
				enter_fault("invalid drive demand", 11);
			} else {
				_last_control_update = cmd.timestamp;
				drive(now, cmd.right, cmd.left);
			}
		} else if (cmd.authorized || !idle) {
			enter_fault("unexpected command", 11);
		}
	}
	if (_state == DriverState::FaultLatched) { _revoked = true; }
	if (current || _revoked) {
		auto &t = cmd.trace;
		t.timestamp = current ? cmd.timestamp : now;
		t.right_sent = _axes[0].applied_setpoint;
		t.left_sent = _axes[1].applied_setpoint;
		t.fault = _fault_id;
		if (_revoked) { t.phase = 6; t.valid = false; }
		log_outputs(now, t);
	}
	diagnostics(now, disarmed && idle && watchdog_pair(now));
	publish_snapshot(now);
	_detail[0].trip = _detail[1].trip = false;
	report_feedback(now);
}
