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

#ifdef RON_UNIFIED
	// The only way to change the selected authority is a fresh module instance.
	if (_session == ron::Session::Shadow && !ron::disarmed(now, armed, status)) {
		_revoked = true;
		return;
	}
	if (_session == ron::Session::Hardware && disarmed &&
	    (_state != DriverState::Disarmed || !ron::disarmed(now, armed, status))) {
		stop_once();
		return;
	}
#endif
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
#ifndef RON_UNIFIED
		if (_state != DriverState::Disarmed || now - _last_idle_command >= IdleRepeatUs) {
			send_zero_and_idle();
		}
#endif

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

#ifdef RON_UNIFIED
	if (!ron::compatible(_session, _param_balance.get(), _param_bal_shdw.get())) {
		stop_once();
		_revoked = true;
		return;
	}
#endif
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
#ifdef RON_UNIFIED
	// Immediate faults never wait for an asynchronous reply.
	if (gate == ron::Gate::Fault || !feedback || !valid_q || !settings) {
		finish_cycle(cycle, {}, false);
		return;
	}

	_cycle = cycle;
	_pending = true;
	ron_control_sample_s sample_msg{};
	sample_msg.timestamp = now;
	ron::copy_sample(sample_msg, in);

	if (!_sample_pub.publish(sample_msg)) { revoke_pipeline(); }
#else
	BalanceOutput out{};
	const bool valid = ron_balance_step(&in, &out);
	finish_cycle(cycle, out, valid);
#endif
}

#ifdef RON_UNIFIED
void ODriveCAN::revoke_pipeline()
{
	_pending = false;
	_dwell = {};
	_shadow = {};
	enter_fault("missing or invalid controller/mixer reply", 11);
	_revoked = true;
	diagnostics(hrt_absolute_time(), false);
}

void ODriveCAN::consume_demand()
{
	ron_wheel_demand_s reply{};
	const auto stamp = _cycle.now;

	if (!_demand_sub.update(&reply) || reply.timestamp != stamp
	    || !ron::fresh(hrt_absolute_time(), stamp, 3999)) {
		revoke_pipeline();
		return;
	}

	_pending = false;
	const auto &in = _cycle.in;

	if (reply.valid && !ron::bounded_demand(in, reply.right, reply.left)) {
		revoke_pipeline();
		return;
	}

	// Reject new drive errors or a changed arming state during calculation.
	receive_frames();
	const auto now = hrt_absolute_time();

	if (_detail[0].trip || _detail[1].trip || !axes_ready(now)
	    || !ron::feedback_valid(now, _cycle.attitude.timestamp_sample, _cycle.rates.timestamp_sample,
				    _axes[0].encoder_timestamp, _axes[1].encoder_timestamp, _cycle.elapsed)
	    || !ron::fresh(now, stamp, 3999)) {
		revoke_pipeline();
		return;
	}

	finish_cycle(_cycle, {reply.right, reply.left}, reply.valid);
	report_feedback(now, _state == DriverState::Active && _last_control_update == _balance_tick);
}
#endif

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
#ifdef RON_UNIFIED
	if (gate != original_gate || (shadow && !ron::disarmed(check, armed, status))
	    || (disarmed && _state != DriverState::Disarmed)
	    || !ron::fresh(check, now, 3999)) {
		revoke_pipeline();
		return;
	}
#endif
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
#ifndef RON_UNIFIED
		if (now - _last_idle_command >= IdleRepeatUs) {
			send_zero_and_idle();
		}
#endif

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

void ODriveCAN::diagnostics(hrt_abstime now, bool safe)
{
	using namespace odrive_can;
	const uint8_t right = configured_node(0);
	const uint8_t left = configured_node(1);
	const auto hb_timeout = _param_heartbeat_timeout_ms.get();
	const bool valid_nodes = right < 63 && left < 63 && left != right;
#ifdef RON_UNIFIED
	const bool recovery = _session == ron::Session::Recover;
	const bool query_allowed = _session == ron::Session::Query || recovery;
#else
	const bool recovery = false;
	const bool query_allowed = true;
#endif
	const bool ready = query_allowed && safe && valid_nodes && hb_timeout >= 50 && hb_timeout <= 300
			   && ron::fresh(now, _axes[0].heartbeat_timestamp, hb_timeout * 1000)
			   && ron::fresh(now, _axes[1].heartbeat_timestamp, hb_timeout * 1000);
	const bool healthy = _axes[0].heartbeat.healthy() && _axes[1].heartbeat.healthy();
	// Never accept a clean heartbeat hiding a fault earlier in the same batch.
	const bool trip = recovery && (_detail[0].trip || _detail[1].trip);

	if (recovery) {
		_detail[0].trip = _detail[1].trip = false;
		const bool seen_both = _axes[0].heartbeat_timestamp && _axes[1].heartbeat_timestamp;

		if (trip || !healthy || (!ready && (_clear.sent || seen_both))) {
			_state = DriverState::FaultLatched;
			_fault_id = 3;
			strncpy(_fault_reason, "drive fault or missing idle confirmation", sizeof(_fault_reason));
			if (_clear.result == 2 || (_clear.result == 1 && trip)) { _clear.result = 5; }
		}
	}

	_clear.confirm(now, ready, healthy && !trip, _axes[0].heartbeat_timestamp, _axes[1].heartbeat_timestamp);

	if (recovery && _clear.result == 2) {
		_state = DriverState::Disarmed;
		_fault_id = 0;
		strncpy(_fault_reason, "none", sizeof(_fault_reason));
	}

	// Match the operator's observed incident. A changed fault needs a new decision.
	bool same_incident = true;
	if (recovery) {
		for (unsigned i = 0; i < AxisCount; ++i) {
			same_incident &= _diag.errors[i] == _detail[i].count
					 && _diag.axis_error[i] == _axes[i].heartbeat.axis_error
					 && _diag.flags[i] == ron::error_flags(_axes[i].heartbeat);
		}
	}
	const bool eligible = ready && !healthy && (!recovery || !_clear.sent);
	ron_drive_clear_s request{};

	if (_clear_sub.update(&request) && (!recovery || !_clear.sent)
	    && _clear.accept(request, now, _diag.timestamp, eligible && same_incident && _diag.clear_ready, right, left)) {
		// Ron has one dual-axis board. A second clear could erase a new incident.
		const Frame clear{make_id(right, Command::ClearErrors), 0, {}};
#ifdef RON_UNIFIED
		_clear_window = recovery;
		const bool written = recovery && transmit(clear);
		_clear_window = false;
#else
		const bool written = transmit_both(clear, Frame{make_id(left, Command::ClearErrors), 0, {}});
#endif
		if (!written) {
			_clear.result = 4;
		}

		_clear.sent = hrt_absolute_time();

	} else if (query_allowed && (recovery ? ready : _state == DriverState::Disarmed) && valid_nodes && now - _last_detail_request >= 50000
		   && _axes[0].heartbeat.axis_state == static_cast<uint8_t>(AxisState::Idle)
		   && _axes[1].heartbeat.axis_state == static_cast<uint8_t>(AxisState::Idle)
		   && ron::fresh(now, _axes[0].heartbeat_timestamp, 300000)
		   && ron::fresh(now, _axes[1].heartbeat_timestamp, 300000)) {
		// Extra error queries feed the 0.5.6 watchdog. Only poll fresh idle axes.
		constexpr Command commands[] = {
#ifndef RON_UNIFIED
			Command::GetMotorError,
#endif
			Command::GetEncoderError,
						Command::GetControllerError, Command::GetBusVoltageCurrent};
		const auto cmd = commands[_poll_index / 2];
		const uint8_t node = configured_node(_poll_index % 2);
		_poll_index = (_poll_index + 1) % (2 * (sizeof(commands) / sizeof(commands[0])));
		_last_detail_request = now;
		transmit(cmd == Command::GetBusVoltageCurrent ? get_bus_voltage_current(node)
			 : Frame{make_id(node, cmd), 8, {}, true});
	}

	if (_fault_id && !_diag.fault) {
		_diag.fault_time = now;
		_diag.last_fault = _fault_id;
	}

	if (now - _diag.timestamp < 200000 && _diag.fault == _fault_id && _diag.clear_result == _clear.result) {
		return;
	}

	_diag.timestamp = now;
	_diag.clear_result = _clear.result;
	_diag.clear_echo = _clear.echo;
	_diag.clear_ready = eligible && _clear.result != 1 && (!recovery || !_clear.sent);
	_diag.fault = _fault_id;
	_diag.driver_state = static_cast<uint8_t>(_state);
	_diag.rx_frames = _rx_frame_count;
	_diag.tx_errors = _tx_error_count;

	for (unsigned i = 0; i < AxisCount; ++i) {
		const auto &a = _axes[i];
		const auto &d = _detail[i];
		_diag.node[i] = configured_node(i);
		_diag.state[i] = a.heartbeat.axis_state;
		_diag.flags[i] = ron::error_flags(a.heartbeat);
		_diag.axis_error[i] = a.heartbeat.axis_error;
		_diag.heartbeat_ms[i] = ron::age_ms(now, a.heartbeat_timestamp);
		_diag.encoder_ms[i] = ron::age_ms(now, a.encoder_timestamp);
		_diag.bus_ms[i] = ron::age_ms(now, a.bus_timestamp);
		_diag.voltage[i] = a.bus.voltage_v;
		_diag.current[i] = a.bus.current_a;
		_diag.valid[i] = (hb_timeout >= 50 && hb_timeout <= 300
				  && ron::fresh(now, a.heartbeat_timestamp, hb_timeout * 1000) ? 8 : 0)
				 | (ron::fresh(now, a.bus_timestamp, 500000) ? 16 : 0);

		for (unsigned j = 0; j < 3; ++j) {
			if (ron::fresh(now, d.stamp[j], 600000)) { _diag.valid[i] |= 1u << j; }
		}

		_diag.motor[i] = d.value[0];
		_diag.encoder[i] = d.value[1];
		_diag.controller[i] = d.value[2];
		_diag.errors[i] = d.count;
		_diag.last_error_time[i] = d.last_time;
		_diag.last_axis[i] = d.last_axis;
		_diag.last_flags[i] = d.last_flags;
		_diag.last_motor[i] = d.last[0];
		_diag.last_encoder[i] = d.last[1];
		_diag.last_controller[i] = d.last[2];
	}

	_diag_pub.publish(_diag);
}

void ODriveCAN::log_outputs(hrt_abstime now, ron_balance_trace_s &t)
{
	t.sequence = ++_sequence;
	t.tx_errors = _tx_error_count;
	t.right_encoder_age_us = ron::fresh(now, _axes[0].encoder_timestamp, UINT32_MAX) ?
				 now - _axes[0].encoder_timestamp : UINT32_MAX;
	t.left_encoder_age_us = ron::fresh(now, _axes[1].encoder_timestamp, UINT32_MAX) ?
				now - _axes[1].encoder_timestamp : UINT32_MAX;
	t.test_motor = _bench.motor;
	t.test_phase = _bench.phase;
	t.test_stop = _bench.stop;
	t.test_value = _bench.value;
	t.command_mode = _journal.mode;
	t.right_queued = _journal.queued[0];
	t.left_queued = _journal.queued[1];
	t.write_mask = _journal.written;
	t.failed_mask = _journal.failed;
	t.idle_mask = _journal.idle;
	// Logging only. Never feed actuator_motors back into other output drivers.
	actuator_outputs_s outputs{};
	outputs.timestamp = now;
	outputs.noutputs = 2;
	outputs.output[0] = t.right_queued;
	outputs.output[1] = t.left_queued;
	_debug_pub.publish(outputs);
	_trace_pub.publish(t);
}

void ODriveCAN::bench(hrt_abstime now, bool allowed, bool transient, hrt_abstime dt)
{
	using namespace odrive_can;
	const unsigned i = _bench.motor - 1;
	const unsigned other = 1 - i;
	const auto node = configured_node(i);
	const auto idle = static_cast<uint8_t>(AxisState::Idle);
	const bool both_idle = _axes[0].heartbeat.axis_state == idle && _axes[1].heartbeat.axis_state == idle;
	const auto &axis = _axes[i];
	const bool closed = axis.heartbeat.axis_state == static_cast<uint8_t>(AxisState::ClosedLoopControl)
			    && axis.heartbeat_timestamp > _state_transition_timestamp;
	const int sign = i == 0 ? _param_right_sign.get() : _param_left_sign.get();
	const float velocity = axis.encoder.velocity_turns_s * sign;
	const int timeout = _param_command_timeout_ms.get();
	const bool configured = ron::finite_float(_param_max_velocity.get()) && ron::finite_float(_param_velocity_slew.get())
				&& configuration_valid() && _param_control_mode.get() == static_cast<int>(ControlMode::Velocity)
				&& _param_watchdog_ms.get() <= 500 && timeout >= 40 && timeout <= 200
				&& _param_balance.get() == 0 && _param_bal_shdw.get() == 0
				&& (sign == 1 || sign == -1) && !_parameter_update_sub.updated();
	const bool safe = allowed && configured && !transient && dt > 0 && dt <= 12000 && axes_ready(now)
			  && _axes[other].heartbeat.axis_state == idle
			  && fabsf(_axes[other].encoder.velocity_turns_s) < 0.03f
			  && velocity > -0.03f && velocity < 0.18f
			  && (_bench.phase == 2 || fabsf(velocity) < 0.03f)
			  && ron::fresh(now, _axes[0].encoder_timestamp, 30000)
			  && ron::fresh(now, _axes[1].encoder_timestamp, 30000)
			  && ron::fresh(now, _axes[0].heartbeat_timestamp, 300000)
			  && ron::fresh(now, _axes[1].heartbeat_timestamp, 300000);
	_detail[0].trip = _detail[1].trip = false;
	actuator_test_s request{};

	for (unsigned n = 0; n < 16 && _test_sub.updated(); ++n) {
		const unsigned before = _test_sub.get_last_generation();
		if (!_test_sub.update(&request) || _test_sub.get_last_generation() - before != 1) {
			_bench.phase = 3;
			_bench.stop = 6;
			break;
		}

		const uint32_t lease = request.action == actuator_test_s::ACTION_DO_CONTROL && timeout > 0 ?
				       math::min(request.timeout_ms, static_cast<uint32_t>(timeout)) : 0;
		ron::ron_test_request(&_bench, now, request.timestamp,
				      request.function - actuator_test_s::FUNCTION_MOTOR1 + 1, request.value, lease);
	}

	const uint32_t action = ron::ron_test_step(&_bench, now, safe && !_test_sub.updated(), both_idle, closed);
	bool ok = true;

	if (action == 1) {
		ok = send_zero_and_idle() && transmit(set_controller_mode(node, ControlMode::Velocity))
		     && transmit(set_input_velocity(node, 0.f))
		     && transmit(set_axis_state(node, AxisState::ClosedLoopControl));
		_state_transition_timestamp = hrt_absolute_time();
		_last_output_update = now;
		_state = DriverState::WaitingForClosedLoop;

	} else if (action == 2) {
		const float target = sign * _bench.value * math::min(0.1f, _param_max_velocity.get());
		const float command = slew(i, target, math::min(0.5f, _param_velocity_slew.get()), now);
		ok = transmit(set_input_velocity(node, command));
		if (ok) {
			_axes[i].applied_setpoint = command;
			_last_output_update = now;
			_state = DriverState::Active;
		}

	} else if (action == 0 && _bench.started) {
		ok = transmit(set_input_velocity(node, 0.f));
#ifdef RON_UNIFIED
	} else if (action == 3) {
		if (_bench.stop >= 4) {
			enter_fault("bench safety or feedback failure", 10);
		} else {
			stop_once();
		}
#else
	} else if (_state == DriverState::Active || _state == DriverState::WaitingForClosedLoop
		   || now - _last_idle_command >= IdleRepeatUs) {
		ok = send_zero_and_idle();
		if (_state != DriverState::FaultLatched) { _state = DriverState::Disarmed; }
#endif
	}

	if (!ok) {
		_bench.phase = 3;
		_bench.stop = 7;
		enter_fault("bench CAN write", 10);
	}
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
