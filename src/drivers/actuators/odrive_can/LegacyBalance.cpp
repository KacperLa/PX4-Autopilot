#include "ODriveCAN.hpp"
#include <matrix/matrix/math.hpp>

void ODriveCAN::balance()
{
	actuator_armed_s armed{};
	vehicle_status_s status{};
	vehicle_attitude_s attitude{};
	vehicle_angular_velocity_s rates{};
	ron_balance_setpoint_s request{};
	ron_balance_cg_s sample{};
	_armed_sub.copy(&armed);
	_status_sub.copy(&status);
	_attitude_sub.copy(&attitude);
	_rate_sub.copy(&rates);
	_request_sub.copy(&request);
	const bool received = _cg_sub.update(&sample);
	const hrt_abstime now = hrt_absolute_time();
	const hrt_abstime elapsed = now - _balance_tick;

	if (_balance_tick != 0 && elapsed > _peak_interval) {
		_peak_interval = elapsed;
	}

	_balance_tick = now;
	const auto gate = ron::gate(now, armed, status, _saw_disarm, _state == DriverState::Disarmed,
				    _state == DriverState::FaultLatched);
	const bool disarmed = gate == ron::Gate::Disarmed;

	if (_bench.motor) {
		// Exclusive volatile session. Never transition into normal drive, even on arm.
		bench(now, disarmed && ron::test_allowed(armed, status), _detail[0].trip || _detail[1].trip, elapsed);
		ron_balance_trace_s trace{};
		trace.timestamp = now;
		trace.interval_us = elapsed == now ? 0 : elapsed;
		trace.phase = 7;
		trace.right_speed = _axes[0].encoder.velocity_turns_s * _param_right_sign.get();
		trace.left_speed = _axes[1].encoder.velocity_turns_s * _param_left_sign.get();
		trace.fault = _fault_id;
		log_outputs(now, trace);
		return;
	}

	if (disarmed) {
		if (_state != DriverState::Disarmed || now - _last_idle_command >= IdleRepeatUs) {
			send_zero_and_idle();
		}

		_state = DriverState::Disarmed;
		_saw_disarm = true;
		_active_since = 0;
		_last_output_update = now;
		strncpy(_fault_reason, "none", sizeof(_fault_reason));
		_fault_id = 0;

		if (_parameter_update_sub.updated()) {
			parameter_update_s update{};
			_parameter_update_sub.copy(&update);
			const auto right = configured_node(0);
			const auto left = configured_node(1);
			updateParams();
			_dwell = {};
			_cg = {};
			_guard = {};
			_shadow = {};

			if (configured_node(0) != right || configured_node(1) != left) {
				_axes[0] = Axis{};
				_axes[1] = Axis{};
				_detail[0] = {};
				_detail[1] = {};
			}
		}
	}

	const bool active = _state == DriverState::Active;
	const int mode = _param_cg_mode.get();
	const auto authority = ron::authority(_param_balance.get(), _param_bal_shdw.get());
	const bool shadow = disarmed && authority == ron::Authority::Shadow;
	const bool cg_valid = _cg.limits(_param_cg_lead.get(), _param_cg_ff.get(),
					_param_ext_v.get(), _param_ext_y.get())
			      && _param_cg_ff.get() <= _param_max_torque.get() * 0.25f
			      && _param_ext_v.get() <= _param_speed_limit.get() * 0.5f
			      && ron::Compensation::configured(mode, _param_cg_max.get(), _param_cg_slew.get(),
			      _param_cg_tmo.get());

	if (cg_valid && (mode == 1 || (active && mode == 2))) {
		_cg.update(now, mode == 2 ? _active_since : 0, elapsed, mode, _param_cg_max.get(),
			   _param_cg_slew.get(), _param_cg_tmo.get(), received ? &sample : nullptr);

	} else {
		_cg.reset();
	}

	// A second clean heartbeat in this same CAN batch must not hide a fault.
	const bool transient = _detail[0].trip || _detail[1].trip;
	_detail[0].trip = _detail[1].trip = false;
	const bool feedback = !transient && ron::feedback_valid(now, attitude.timestamp_sample, rates.timestamp_sample,
			      _axes[0].encoder_timestamp, _axes[1].encoder_timestamp, elapsed) && axes_ready(now);
	const matrix::Quatf q(attitude.q);
	const float norm = q.norm_squared();
	const bool valid_q = ron::finite_float(norm) && norm > 0.99f && norm < 1.01f;
	const matrix::Eulerf euler(valid_q ? q : matrix::Quatf(1.f, 0.f, 0.f, 0.f));
	BalanceInput in{};
	in.lean = -euler.theta();
	in.roll = euler.phi();
	in.rate = -rates.xyz[1];
	in.roll_rate = rates.xyz[0];
	in.yaw_rate = rates.xyz[2];
	in.right = _axes[0].encoder.velocity_turns_s;
	in.left = _axes[1].encoder.velocity_turns_s;

	if (active && request.timestamp > _active_since && ron::fresh(now, request.timestamp, 100000)) {
		in.speed_sp = request.speed_turns_s;
		in.yaw_sp = request.yaw_rate;
	}

	// Local requests retain priority, including an explicit zero request.
	if (_cg.current && (shadow || (active && mode == 2))) {
		in.reaction = _cg.reaction;

		if (shadow || !(request.timestamp > _active_since && ron::fresh(now, request.timestamp, 100000))) {
			in.speed_sp = _cg.speed;
			in.yaw_sp = _cg.yaw;
		}
	}

	in.kp = _param_kp.get();
	in.kd = _param_kd.get();
	in.kv = _param_kv.get();
	in.ky = _param_ky.get();
	in.trim = _param_trim.get();
	in.limit = _param_max_torque.get();
	in.slew = _param_torque_slew.get();
	in.speed_limit = _param_speed_limit.get();
	in.right_sign = _param_right_sign.get();
	in.left_sign = _param_left_sign.get();
	in.prev_right = _axes[0].applied_setpoint;
	in.prev_left = _axes[1].applied_setpoint;
	in.dt = static_cast<float>(elapsed) * 1e-6f;
	in.active = active || shadow;
	in.cg = shadow ? _cg.target : _cg.applied;

	if (shadow) {
		in.prev_right = _shadow.right;
		in.prev_left = _shadow.left;
	}
	in.tilt = _param_tilt.get();
	in.rate_limit = _param_rate_limit.get();

	const bool enabled = authority == ron::Authority::Balance;
	const int sat_ms = _param_bal_sat.get();
	const int run_ms = _param_bal_run.get();
	const bool protections = sat_ms >= 100 && sat_ms <= 2000 && run_ms >= 60 && run_ms <= 500;
	const bool settings = protections && cg_valid && configuration_valid()
				&& _param_control_mode.get() == static_cast<int32_t>(odrive_can::ControlMode::Torque)
				&& _param_command_timeout_ms.get() >= 40 && _param_watchdog_ms.get() <= 500
				&& _param_heartbeat_timeout_ms.get() >= 50 && _param_heartbeat_timeout_ms.get() <= 300
				&& _param_feedback_timeout_ms.get() >= 20 && _param_feedback_timeout_ms.get() <= 2000;
	const ControlCycle cycle{in, attitude, rates, now, elapsed, mode, sat_ms, run_ms, gate,
				 active, shadow, cg_valid, feedback, valid_q, enabled, protections, settings};
	BalanceOutput out{};
	const bool valid = ron_balance_step(&in, &out);
	finish_cycle(cycle, out, valid);
}


void ODriveCAN::finish_cycle(const ControlCycle &cycle, BalanceOutput out, bool valid)
{
	const auto &[in, attitude, rates, now, elapsed, mode, sat_ms, run_ms, original_gate,
		     active, shadow, cg_valid, feedback, valid_q, enabled, protections, settings] = cycle;
	actuator_armed_s armed{};
	vehicle_status_s status{};
	_armed_sub.copy(&armed);
	_status_sub.copy(&status);
	const auto check = hrt_absolute_time();
	const auto gate = ron::gate(check, armed, status, _saw_disarm, _state == DriverState::Disarmed,
				    _state == DriverState::FaultLatched);
	const bool disarmed = gate == ron::Gate::Disarmed;
	const bool configured = enabled && settings;
	const bool upright = valid_q && valid;
	const bool evaluated = (active || shadow) && feedback && upright && cg_valid && protections;
	BalanceTerms terms{};
	uint32_t warnings{};

	if (evaluated) {
		warnings = ron_guard(&in, &_guard, &terms, static_cast<uint32_t>(elapsed), sat_ms, run_ms);

	} else {
		_guard = {};
	}

	_shadow = (shadow && evaluated) ? out : BalanceOutput{};
	const auto idle = static_cast<uint8_t>(odrive_can::AxisState::Idle);
	const bool both_idle = _axes[0].heartbeat.axis_state == idle && _axes[1].heartbeat.axis_state == idle;

	if (disarmed) {
		const bool clear = !armed.kill && !armed.termination && !armed.lockdown && !armed.in_esc_calibration_mode
				   && !status.failsafe && status.nav_state == vehicle_status_s::NAVIGATION_STATE_MANUAL
				   && attitude.quat_reset_counter == _reset_counter;
		_dwell.update(now, clear && configured && feedback && upright && both_idle, _param_dwell.get());
		_reset_counter = attitude.quat_reset_counter;

	} else if (gate == ron::Gate::Wait || _state == DriverState::FaultLatched) {
		if (now - _last_idle_command >= IdleRepeatUs) {
			send_zero_and_idle();
		}

		if (!feedback || !upright || !both_idle || attitude.quat_reset_counter != _reset_counter) {
			_dwell = {};
		}

	} else if (gate != ron::Gate::Run) {
		enter_fault("arming or mode interlock", 1);

	} else if (!configured) {
		enter_fault("balance configuration", 2);

	} else if (!feedback) {
		enter_fault("stale feedback, axis health or late tick", 3);

	} else if (!valid_q || attitude.quat_reset_counter != _reset_counter) {
		enter_fault("attitude invalid or reset", 4);

	} else if (!upright) {
		enter_fault("tilt, rates, speed or control limits", 5);

	} else if (warnings & 8u) {
		enter_fault("diverging lean and base speed", 8);

	} else if (warnings & 4u) {
		enter_fault("sustained balance torque saturation", 9);

	} else if (_state == DriverState::Disarmed && (!_dwell.ready || !both_idle)) {
		enter_fault("upright dwell or idle axes required", 6);

	} else {
		_last_control_update = now;
		drive(now, out.right, out.left);

		if (!active && _state == DriverState::Active) {
			_active_since = now;
		}
	}

	if (_state == DriverState::FaultLatched) {
		_dwell = {};
		_cg.reset();
	}

	diagnostics(now, disarmed && !armed.kill && !armed.lockdown && !armed.termination
		    && !armed.in_esc_calibration_mode && !status.failsafe && _param_balance.get() == 0 && both_idle);

	if (now - _last_report >= CommandPeriodUs || _state != _reported_state) {
		_last_report = now;
		_reported_state = _state;
		ron_balance_status_s report{};
		report.timestamp = now;
		report.accepted_echo = _cg.accepted;
		report.interval_us = now == elapsed ? 0 : static_cast<uint32_t>(elapsed);
		report.rejected = _cg.rejected;
		report.lean = in.lean;
		report.roll = in.roll;
		report.pitch_rate = in.rate;
		report.yaw_rate = in.yaw_rate;
		report.right_velocity = in.right;
		report.left_velocity = in.left;
		report.right_torque = _axes[0].applied_setpoint;
		report.left_torque = _axes[1].applied_setpoint;
		report.cg_target = _cg.target;
		report.cg_applied = _cg.applied;
		report.trim = in.trim;
		report.state = static_cast<uint8_t>(_state);
		report.fault = _fault_id;
		report.cg_mode = mode;
		const bool limited = active && (fabsf(out.right) >= in.limit || fabsf(out.left) >= in.limit);
		report.flags = (feedback && valid_q ? 1 : 0) | (_cg.current ? 2 : 0) | (enabled ? 4 : 0)
			       | (_dwell.ready ? 8 : 0) | (limited ? 16 : 0);
		_cg.remember(now);
		_balance_pub.publish(report);
	}

	// Shadow requests are observable here only. They never reach drive().
	ron_balance_trace_s t{};
	t.timestamp = now;
	t.interval_us = now == elapsed ? 0 : elapsed;
	t.attitude_age_us = ron::fresh(now, attitude.timestamp_sample, UINT32_MAX) ?
			     now - attitude.timestamp_sample : UINT32_MAX;
	t.rate_age_us = ron::fresh(now, rates.timestamp_sample, UINT32_MAX) ?
			 now - rates.timestamp_sample : UINT32_MAX;
	t.lean = in.lean;
	t.roll = in.roll;
	t.pitch_rate = in.rate;
	t.right_speed = in.right * in.right_sign;
	t.left_speed = in.left * in.left_sign;
	t.proportional = terms.p;
	t.derivative = terms.d;
	t.velocity = terms.v;
	t.turn = terms.turn;
	t.reaction = in.reaction;
	t.right_request = evaluated ? out.right : 0.f;
	t.left_request = evaluated ? out.left : 0.f;
	t.right_sent = _axes[0].applied_setpoint;
	t.left_sent = _axes[1].applied_setpoint;
	t.speed_sp = in.speed_sp;
	t.yaw_sp = in.yaw_sp;
	t.payload_kg = _cg.payload;
	t.confidence = _cg.confidence;
	t.cg_velocity = _cg.velocity;
	t.fault = _fault_id;
	t.valid = evaluated;
	t.warnings = warnings;
	t.saturation_ms = _guard.saturation_us / 1000;
	t.phase = _state == DriverState::FaultLatched ? 6 : _state == DriverState::Active ? 5 :
		  _state == DriverState::WaitingForClosedLoop ? 4 : shadow ? 2 : _dwell.ready ? 3 : _saw_disarm ? 1 : 0;
	t.inhibits = (!enabled ? 1u : 0u) | (!settings ? 2u : 0u) | (!feedback ? 4u : 0u)
		     | (!valid_q ? 8u : 0u) | (!upright ? 16u : 0u) | (_state == DriverState::Disarmed && !both_idle ? 32u : 0u)
		     | (!_dwell.ready ? 64u : 0u) | (gate == ron::Gate::Fault ? 128u : 0u)
		     | (status.nav_state != vehicle_status_s::NAVIGATION_STATE_MANUAL ? 256u : 0u)
		     | (armed.kill || armed.termination || armed.lockdown || armed.in_esc_calibration_mode || status.failsafe ? 512u : 0u);

	if (armed.kill) { t.inhibits |= 1024u; }

	if (elapsed > 5000 && now != elapsed) { ++_late_ticks; }

	t.late_ticks = _late_ticks;
	t.work_us = hrt_elapsed_time(&_tick_start);
	if (t.work_us > _peak_work) { _peak_work = t.work_us; }

	t.peak_work_us = _peak_work;
	t.yaw_rate = in.yaw_rate;
	t.cg_applied = in.cg;
	t.trim = in.trim;
	t.torque_limit = in.limit;
	t.torque_slew = in.slew;
	log_outputs(now, t);
}

// Run after control. No feedback into the control or arming paths.
void ODriveCAN::update_odometry()
{
	vehicle_attitude_s attitude{};
	_attitude_sub.copy(&attitude);
	const hrt_abstime now = hrt_absolute_time();
	const matrix::Quatf q(attitude.q);
	const float norm = q.norm_squared();
	const bool ok = ron::finite_float(norm) && norm > 0.99f && norm < 1.01f;
	const matrix::Eulerf euler(ok ? q : matrix::Quatf(1.f, 0.f, 0.f, 0.f));
	const ron::OdomSample sample{
		_axes[0].encoder_timestamp, _axes[1].encoder_timestamp, attitude.timestamp_sample,
		_axes[0].encoder.position_turns, _axes[1].encoder.position_turns,
		euler.theta(), euler.psi(), _param_radius.get(), _param_track.get(),
		_param_right_sign.get(), _param_left_sign.get(), attitude.quat_reset_counter,
		uint32_t(ok && fabsf(euler.phi()) < 1.3f && axes_ready(now))
	};
	ron_odometry_s message{};

	if (_odom.update(now, sample, message)) {
		_odom_pub.publish(message);
	}
}
