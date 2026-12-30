// The same numeric setpoint has different units in a bench and a torque session.
{
	ODriveCAN d;
	d._axes[0].applied_setpoint = .125f;
	d._axes[1].applied_setpoint = -.25f;
	d.publish_snapshot(1000000);
	const auto &w = d._feedback_pub.sample;
	assert(w.command_mode == 2 && w.applied_turns_s[0] == .125f && w.applied_turns_s[1] == -.25f);
	assert(w.applied_nm[0] == 0 && w.applied_nm[1] == 0);
	d._param_balance.v = 1;
	d._param_control_mode.v = int(ControlMode::Torque);
	d.publish_snapshot(1004000);
	assert(w.command_mode == 1 && w.applied_nm[0] == .125f && w.applied_nm[1] == -.25f);
	assert(w.applied_turns_s[0] == 0 && w.applied_turns_s[1] == 0);
	d._session = ron::Session::Shadow;
	d.publish_snapshot(1008000);
	assert(!w.command_mode && !w.applied_nm[0] && !w.applied_turns_s[1]);
}
// Feed both encoders through the production publication path. The raw
// speed spike must survive even when position implies a slower speed.
{
	ODriveCAN d;
	constexpr uint64_t start = 1000000;
	for (unsigned i = 0; i <= 50; ++i) {
		const auto now = start + i * 4000;
		for (unsigned j = 0; j < 2; ++j) {
			auto &axis = d._axes[j];
			axis.encoder_timestamp = now - j * 1000;
			axis.encoder.position_turns = (j ? -1.f : 1.f) * i * .001f;
			axis.encoder.velocity_turns_s = j ? -.68056f : 0.f;
		}
		d.publish_snapshot(now);
		const auto &w = d._feedback_pub.sample;
		assert(w.turns_s[1] == -.68056f && w.turns_s[0] == 0.f);
		if (i < 9) {
			assert(std::isnan(w.position_velocity[0]));
		} else {
			assert(fabsf(w.position_velocity[0] - .25f) < .00001f);
			assert(fabsf(w.position_velocity[1] + .25f) < .00001f);
		}
	}
	assert(d.tx.empty());
}
{
	ron::WheelVelocity v;
	assert(std::isnan(v.update(1, 0, 0.f)));
	assert(std::isnan(v.update(100000, 100000, 0.f)));
	assert(fabsf(v.update(141000, 141000, .041f) - 1.f) < .00001f);
	assert(fabsf(v.update(145000, 141000, .041f) - 1.f) < .00001f);
	assert(std::isnan(v.update(172000, 141000, .041f)));
	assert(std::isnan(v.update(181000, 181000, .082f)));
	assert(std::isnan(v.update(230000, 230000, 1.f)));
	assert(std::isnan(v.update(231000, 229000, 1.f)));
	assert(std::isnan(v.update(232000, 233000, 1.f)));
	assert(std::isnan(v.update(235000, 235000, NAN)));
}
// Exercise the actual hardware session consumer with a fake CAN sink.
for (int test = 0; test < 42; ++test) {
	ODriveCAN d;
	clock_us = 1000000;
	d._session = ron::Session::Hardware;
	d._session_id = clock_us - 50000;
	d._state = ODriveCAN::DriverState::Active;
	d._param_balance.v = 1;
	d._param_control_mode.v = int(ControlMode::Torque);
	d._param_max_torque.v = 2;
	d._param_torque_slew.v = 100;
	d._last_command = clock_us - 4200;
	d._saw_disarm = true;
	for (auto &axis : d._axes) { axis.heartbeat.axis_state = 8; }
	d.refresh();
	auto &a = d._armed_sub.sample;
	a.armed = true;
	a.timestamp = clock_us;
	auto &s = d._status_sub.sample;
	s.timestamp = clock_us;
	s.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
	s.nav_state = vehicle_status_s::NAVIGATION_STATE_MANUAL;
	auto &cmd = d._command_sub.sample;
	cmd.timestamp = clock_us - 200;
	cmd.session = d._session_id;
	cmd.state = uint8_t(d._state);
	cmd.gate = uint8_t(ron::Gate::Run);
	cmd.valid_until = clock_us + 500;
	cmd.authorized = true;
	cmd.dt = .004f;
	cmd.right = .2f;
	cmd.left = -.2f;
	d._command_sub.updated = true;
	if (test >= 17 && test <= 22) {
		a.armed = false;
		s.arming_state = vehicle_status_s::ARMING_STATE_DISARMED;
		s.latest_disarming_reason = vehicle_status_s::ARM_DISARM_REASON_PREFLIGHT_INACTION;
		d._last_control_update = d._last_command;
		d._command_sub.updated = false;
		if (test == 18) { a.kill = true; }
		if (test == 19) { s.latest_disarming_reason = 0; }
		if (test == 20) { s.timestamp -= 20001; }
		if (test == 21) { s.failsafe = true; }
		if (test == 22) { s.nav_state = 99; }
	}
	if (test >= 23 && test <= 26) {
		s.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER;
		s.nav_state_timestamp = clock_us - 500;
		if (test == 24) { s.failsafe = true; }
		if (test == 25) { a.kill = true; }
		if (test == 26) { s.nav_state_timestamp = clock_us - 100; }
	}
	if (test >= 27) {
		d._last_control_update = d._last_command;
		a.armed = test == 28;
		s.arming_state = (test == 29 || test == 30) ? vehicle_status_s::ARMING_STATE_ARMED
				: vehicle_status_s::ARMING_STATE_DISARMED;
		s.latest_disarming_reason = vehicle_status_s::ARM_DISARM_REASON_COMMAND_EXTERNAL;
		if (test == 31) { a.kill = true; }
		if (test == 32) { s.failsafe = true; }
		if (test == 33) { d.drop = 2; }
		if (test == 34) { cmd.fault = 5; }
		if (test == 35) { s.timestamp -= 20001; }
		if (test == 36) { s.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER; }
		if (test == 37) { d._state = ODriveCAN::DriverState::WaitingForClosedLoop; }
		if (test == 41) { d._command_sub.updated = false; }
		d.service_motion();
		assert(d._revoked && d.attempts == 4);
		if (test >= 31 && test <= 35) {
			assert(!d._operator_stop && d._fault_id);
			continue;
		}
		assert(d._operator_stop && !d._fault_id);
		for (int i : {0, 1}) {
			assert(command(d.tx[i].id) == Command::SetInputTorque && get_le<float>(d.tx[i].data) == 0);
			assert(command(d.tx[i+2].id) == Command::SetAxisRequestedState && d.tx[i+2].data[0] == 1);
		}
		clock_us += 4000;
		a.armed = false;
		if (test != 30) { s.arming_state = vehicle_status_s::ARMING_STATE_DISARMED; }
		if (test == 38) { a.lockdown = true; }
		if (test == 39) { d._detail[1].trip = true; }
		d._axes[0].heartbeat.axis_state = 1;
		d.refresh();
		d.service_links(clock_us);
		d.finish_operator_stop();
		assert(d._revoked);
		if (test == 30 || test == 38 || test == 39) {
			assert(d._fault_id && !d._operator_stop);
			continue;
		}
		assert(!d._fault_id && d._operator_stop && d._link[1].stopping);
		clock_us += test == 40 ? 150000 : 4000;
		if (test != 40) { d._axes[1].heartbeat.axis_state = 1; }
		d.refresh();
		d.service_links(clock_us);
		d.finish_operator_stop();
		assert(!d._operator_stop);
		if (test == 40) {
			assert(d._revoked && d._fault_id == 12);
			continue;
		}
		assert(!d._revoked && !d._fault_id && d._state == ODriveCAN::DriverState::Disarmed);
		assert(d._session_id == clock_us && d._session_id != cmd.session && !d._saw_disarm);
		assert(!d._last_command && !d._last_control_update && d.tx.size() == 4);
		d._command_sub.updated = true;
		d.service_motion();
		assert(!d._fault_id && d.tx.size() == 4 && d._saw_disarm);
		continue;
	}
	switch (test) {
	case 1: cmd.session--; d._last_command = clock_us - 8001; break;
	case 2: cmd.timestamp = d._last_command; break;
	case 3: cmd.timestamp = clock_us - 4000; break;
	case 4: cmd.timestamp = clock_us + 1; break;
	case 5: cmd.gate = uint8_t(ron::Gate::Disarmed); break;
	case 6: cmd.state = 0; break;
	case 7: cmd.authorized = false; break;
	case 8: cmd.valid_until = clock_us - 1; break;
	case 9: cmd.left = NAN; break;
	case 10: cmd.right = .5f; break;
	case 11: cmd.fault = 5; break;
	case 12: a.kill = true; break;
	case 13: d._detail[1].trip = true; break;
	case 14: d._command_sub.updated = false; d._last_command = clock_us - 8001; break;
	case 15: d._axes[0].encoder_timestamp -= 30001; break;
	case 16: // Controller published after the CAN tick started, before validation.
		cmd.timestamp = clock_us + 100;
		clock_us += 200;
		break;
	}
	d.service_motion();
	if (test >= 17 && test <= 22) { assert(d._fault_id == (test == 17 ? 13 : 1)); }
	assert(d.diagnostic_calls == 1);
	assert(d._feedback_pub.sample.session == d._session_id);
	if (test == 26) {
		assert(d.tx.empty() && !d._revoked && d._last_command == clock_us - 4200);
	} else if (!test || test == 16 || test == 23) {
		assert(!d._revoked && d.tx.size() == 2);
		assert(get_le<float>(d.tx[0].data) == .2f && get_le<float>(d.tx[1].data) == -.2f);
	} else {
		assert(d._revoked && d._state == ODriveCAN::DriverState::FaultLatched && d.tx.size() == 4);
		for (int i : {0, 1}) {
			assert(odrive_can::command(d.tx[i].id) == Command::SetInputTorque && get_le<float>(d.tx[i].data) == 0);
			assert(odrive_can::command(d.tx[2+i].id) == Command::SetAxisRequestedState && d.tx[2+i].data[0] == 1);
		}
	}
}
