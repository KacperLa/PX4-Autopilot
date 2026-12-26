#include "ODriveCAN.hpp"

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
	// Clear requires confirmed links. Polling a new health sample must
	// not itself look like a failed idle confirmation after a clear.
#ifdef RON_UNIFIED
	const bool confirmed = _link[0].confirmed(now) && _link[1].confirmed(now);
	const bool demand = __atomic_exchange_n(&_details_requested, false, __ATOMIC_ACQ_REL);
	if (demand && query_allowed && !_details_until) {
		_poll_index = 0;
		_details_until = now + 1000000;
	}
	if (now >= _details_until || _revoked || _config_changed || _link[0].isolated || _link[1].isolated) {
		_details_until = 0;
	}
	const bool detail_slot = _details_until && _link[0].spaced(now) && _link[1].spaced(now) && confirmed;
#else
	const bool confirmed = true;
	const bool detail_slot = true;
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
	const bool eligible = ready && confirmed && !healthy && (!recovery || !_clear.sent);
	ron_drive_clear_s request{};
	bool have_request = _clear_sub.update(&request);
	bool can_clear = eligible && same_incident && _diag.clear_ready;
#ifdef RON_UNIFIED
	// A normal health poll may start after the operator saw a confirmed pair.
	// Keep only the original request for at most five 4 ms cycles. Never
	// extend its deadline on duplicate input, or retry a CAN write.
	constexpr hrt_abstime clear_wait_us = 20000;

	if (_pending_clear.timestamp) {
		request = _pending_clear;
		_pending_clear = {};
		have_request = true;
	}

	if (recovery && have_request && !_clear.sent) {
		const bool timely = ron::fresh(now, request.timestamp, clear_wait_us);
		can_clear &= timely;

		if (!confirmed && timely && ready && !healthy && same_incident && _diag.clear_ready) {
			bool awaiting_reply = true;

			for (const auto &link : _link) {
				awaiting_reply &= link.confirmed(now) || (!link.isolated && !link.stopping && link.replies
						  && link.answered <= link.requested && ron::fresh(now, link.requested, link.reply_window));
			}

			// Validate on a copy so the real guard consumes the echo only once.
			auto preview = _clear;

			if (awaiting_reply && preview.accept(request, now, _diag.timestamp, true, right, left)) {
				_pending_clear = request;
				return;
			}
		}
	}
#endif

	if (have_request && (!recovery || !_clear.sent)
	    && _clear.accept(request, now, _diag.timestamp, can_clear, right, left)) {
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

	} else if (detail_slot && query_allowed && (recovery ? ready : _state == DriverState::Disarmed) && valid_nodes && now - _last_detail_request >= 50000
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
			Command::GetControllerError};
		const auto cmd = commands[_poll_index / 2];
		const uint8_t node = configured_node(_poll_index % 2);
		_poll_index = (_poll_index + 1) % (2 * (sizeof(commands) / sizeof(commands[0])));
#ifdef RON_UNIFIED
		if (!_poll_index) { _details_until = 0; }
#endif
		_last_detail_request = now;
		transmit(Frame{make_id(node, cmd), 8, {}, true});
	}

	if (_fault_id && !_diag.fault) {
		_diag.fault_time = now;
		_diag.last_fault = _fault_id;
	}

	// Poll and report periods are harmonics. Do not sample a pending
	// transaction forever when the first confirmed pair arrives between reports.
	const bool clear_ready = eligible && _clear.result != 1 && (!recovery || !_clear.sent);
	if (!(clear_ready && !_diag.clear_ready) && now - _diag.timestamp < 200000 && _diag.fault == _fault_id && _diag.clear_result == _clear.result) {
		return;
	}

	_diag.timestamp = now;
	_diag.clear_result = _clear.result;
	_diag.clear_echo = _clear.echo;
	_diag.clear_ready = clear_ready;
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
		// Preserve the diagnostic wire layout. Only PX4's power module reports battery data.
		_diag.bus_ms[i] = UINT16_MAX;
		_diag.voltage[i] = NAN;
		_diag.current[i] = NAN;
		_diag.valid[i] = (hb_timeout >= 50 && hb_timeout <= 300
				  && ron::fresh(now, a.heartbeat_timestamp, hb_timeout * 1000) ? 8 : 0);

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
#ifdef RON_UNIFIED
	if (_revoked) { return; }
	_single.opened = _bench.opened;
	const int lease_ms = _param_command_timeout_ms.get();
	_single.max_timeout_ms = lease_ms >= 40 && lease_ms <= 200 ? lease_ms : 0;
	_wheel_test.update(AxisCount, 0.f, &_single);
	if (_single.rejected || now < _bench.opened || now - _bench.opened >= 30000000
	    || (_bench.started && (!_wheel_test.inTestMode() || now - _bench.started >= 1000000))) {
		_bench.phase = 3;
		_bench.stop = _single.rejected ? 3 : 1;
		stop_once();
		return;
	}
	if (!_wheel_test.inTestMode()) { return; }

	float output[AxisCount]{};
	_wheel_test.overrideValues(output, AxisCount);
	_bench.motor = _single.function - int(OutputFunction::Motor1) + 1;
	_bench.value = output[_bench.motor - 1];
	if (!_bench.started) { _bench.started = now; }
#endif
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
				&& (sign == 1 || sign == -1)
#ifdef RON_UNIFIED
				&& !configuration_changed();
#else
				&& !_parameter_update_sub.updated();
#endif
	constexpr float bench_trip_turns_s = 60.f / 60.f; // Measured speed, independent of the 10 RPM command cap.
#ifdef RON_UNIFIED
	const bool feedback_ok = ron::finite_float(axis.encoder.position_turns)
				 && ron::finite_float(velocity) && fabsf(velocity) < bench_trip_turns_s;
#else
	const bool feedback_ok = velocity > -0.03f && velocity < bench_trip_turns_s;
#endif
	const bool safe = allowed && configured && !transient && dt > 0 && dt <= 12000 && axes_ready(now)
			  && _axes[other].heartbeat.axis_state == idle
			  && fabsf(_axes[other].encoder.velocity_turns_s) < 0.03f
			  && feedback_ok
			  && (_bench.phase == 2 || fabsf(velocity) < 0.03f)
			  && ron::fresh(now, _axes[0].encoder_timestamp, 30000)
			  && ron::fresh(now, _axes[1].encoder_timestamp, 30000)
			  && ron::fresh(now, _axes[0].heartbeat_timestamp, 300000)
			  && ron::fresh(now, _axes[1].heartbeat_timestamp, 300000);
	_detail[0].trip = _detail[1].trip = false;
#ifdef RON_UNIFIED
	// PX4 owns the request and release. The drive must first acknowledge
	// closed loop before it may receive nonzero velocity.
	uint32_t action = 0;
	if (!safe || !_link[0].motion_ready(now) || !_link[1].motion_ready(now)) {
		_bench.stop = 4;
	} else if (_state == DriverState::Disarmed && both_idle) {
		action = 1;
	} else if ((_state == DriverState::WaitingForClosedLoop || _state == DriverState::Active) && closed) {
		action = 2;
	} else if (_state != DriverState::WaitingForClosedLoop || !both_idle || now - _bench.started >= 300000) {
		_bench.stop = 5;
	}
	if (_bench.stop) {
		_bench.phase = 3;
		enter_fault("actuator test interlock", 10);
		return;
	}
	if (action) { _bench.phase = action; }
#else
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
#endif
	bool ok = true;

	if (action == 1) {
		ok = send_zero_and_idle() && transmit(set_controller_mode(node, ControlMode::Velocity))
		     && transmit(set_input_velocity(node, 0.f))
		     && transmit(set_axis_state(node, AxisState::ClosedLoopControl));
		_state_transition_timestamp = hrt_absolute_time();
		_last_output_update = now;
		_state = DriverState::WaitingForClosedLoop;

	} else if (action == 2) {
		constexpr float bench_limit_turns_s = 10.f / 60.f;
		const float target = sign * _bench.value * math::min(bench_limit_turns_s, _param_max_velocity.get());
		const float command = slew(i, target, math::min(0.5f, _param_velocity_slew.get()), now);
		ok = transmit(set_input_velocity(node, command));
		if (ok) {
			_axes[i].applied_setpoint = command;
			_last_output_update = now;
			_state = DriverState::Active;
		}

	} else if (action == 0 && _bench.started) {
		ok = transmit(set_input_velocity(node, 0.f));
#ifndef RON_UNIFIED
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
