#include "BalanceTuning.hpp"
#include "Stage.hpp"
#include <uORB/topics/ron_sim_reply.h>
#include "ControlStages.hpp"
#include "DriveState.hpp"
#include "Session.hpp"
#include "CANSimple.hpp"
#include <px4_platform_common/module_params.h>
#include <matrix/matrix/math.hpp>
#include <uORB/topics/ron_drive_feedback.h>
#include <uORB/topics/ron_drive_command.h>

using ron::DriverState;

class RonController final : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	RonController() : ModuleParams(nullptr), ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default) {}
	static int spawn(int argc, char **)
	{
		if (argc != 1) { return PX4_ERROR; }
		auto *c = new RonController();
		if (!c) { return PX4_ERROR; }
		if (!c->_sim.registerCallback() || !c->_reply.registerCallback()) {
			c->_sim.unregisterCallback();
			c->_reply.unregisterCallback();
			delete c;
			return PX4_ERROR;
		}
		desc.object.store(c);
		desc.task_id = task_id_is_work_queue;
		c->ScheduleOnInterval(4000, 4000);
		return PX4_OK;
	}
	static int usage(const char *) { return ron::Stage<ron::Controller>::usage(nullptr); }
	static int custom(int, char **) { return usage(nullptr); }
	void Run() override;
private:
	static constexpr uint64_t CommandPeriodUs = 20000;
	uORB::SubscriptionCallbackWorkItem _sim{this, ORB_ID(ron_control_sample)};
	uORB::SubscriptionCallbackWorkItem _reply{this, ORB_ID(ron_wheel_demand)};
	uORB::Subscription _feedback{ORB_ID(ron_drive_feedback)};
	uORB::Publication<ron_effort_s> _effort{ORB_ID(ron_effort)};
	uORB::Publication<ron_drive_command_s> _commands{ORB_ID(ron_drive_command)};
	ron_drive_feedback_s _w{};
	ron_drive_command_s _command{};
	DriverState _state{DriverState::Disarmed};
	uint8_t _fault_id{}, _reset_counter{};
	bool _pending{}, _saw_disarm{};
	uint64_t _sim_stamp{};
	uint32_t _generation{};
	uORB::Publication<ron_sim_reply_s> _sim_result{ORB_ID(ron_sim_reply)};
	void submit();
	void simulate(const ron_control_sample_s &sample);
	void reply(BalanceOutput out, uint32_t trip, uint32_t warnings, const BalanceTerms &terms);

	void balance();
	void enter_fault(const char *, uint8_t code)
	{
		_fault_id = code;
		_state = DriverState::FaultLatched;
	}
	void fail_cycle()
	{
		_pending = false;
		_dwell = {};
		_shadow = {};
		_command.authorized = false;
		_command.fault = 11;
		_commands.publish(_command);
	}
	struct ControlCycle {
		BalanceInput in;
		vehicle_attitude_s attitude;
		vehicle_angular_velocity_s rates;
		hrt_abstime now, elapsed;
		int mode, sat_ms, run_ms;
		ron::Gate original_gate;
		bool active, shadow, cg_valid, feedback, valid_q, enabled, protections, settings;
	};
	ControlCycle _cycle{};
	void finish_cycle(const ControlCycle &cycle, BalanceOutput out, bool valid);
	uORB::Subscription _armed_sub{ORB_ID(actuator_armed)};
	uORB::Subscription _status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _rate_sub{ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _request_sub{ORB_ID(ron_balance_setpoint)};
	hrt_abstime _balance_tick{0};
	hrt_abstime _peak_interval{0};
	hrt_abstime _active_since{0};
	hrt_abstime _last_report{0};
	DriverState _reported_state{DriverState::Disarmed};
	ron::Dwell _dwell{};
	ron::Compensation _cg{};
	BalanceGuard _guard{};
	BalanceOutput _shadow{};
	uint32_t _peak_work{}, _late_ticks{};
	hrt_abstime _tick_start{};
	uORB::Subscription _cg_sub{ORB_ID(ron_balance_cg)};
	uORB::Publication<ron_balance_status_s> _balance_pub{ORB_ID(ron_balance_status)};
	ron::BalanceTuning _tuning{this};
	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::ODRV_OD_RADIUS>) _param_radius,
		(ParamFloat<px4::params::ODRV_OD_TRACK>) _param_track,
		(ParamInt<px4::params::ODRV_BAL_SHDW>) _param_bal_shdw,
		(ParamFloat<px4::params::ODRV_CG_LEAD>) _param_cg_lead,
		(ParamFloat<px4::params::ODRV_CG_FF>) _param_cg_ff,
		(ParamFloat<px4::params::ODRV_EXT_V>) _param_ext_v,
		(ParamFloat<px4::params::ODRV_EXT_Y>) _param_ext_y,
		(ParamInt<px4::params::ODRV_CG_MODE>) _param_cg_mode,
		(ParamFloat<px4::params::ODRV_CG_MAX>) _param_cg_max,
		(ParamFloat<px4::params::ODRV_CG_SLEW>) _param_cg_slew,
		(ParamInt<px4::params::ODRV_CG_TMO>) _param_cg_tmo,
		(ParamInt<px4::params::ODRV_BAL_DWELL>) _param_dwell,
		(ParamInt<px4::params::ODRV_BAL_EN>) _param_balance,
		(ParamInt<px4::params::ODRV_CTRL_MODE>) _param_control_mode,
		(ParamInt<px4::params::ODRV_CMD_TMO>) _param_command_timeout_ms,
		(ParamInt<px4::params::ODRV_HB_TMO>) _param_heartbeat_timeout_ms,
		(ParamInt<px4::params::ODRV_FB_TMO>) _param_feedback_timeout_ms,
		(ParamInt<px4::params::ODRV_WDOG_MS>) _param_watchdog_ms
	)
};

ModuleBase::Descriptor RonController::desc{spawn, custom, usage};
extern "C" __EXPORT int ron_controller_main(int argc, char **argv)
{
	return ModuleBase::main(RonController::desc, argc, argv);
}

void RonController::Run()
{
	if (should_exit()) {
		_sim.unregisterCallback();
		_reply.unregisterCallback();
		ScheduleClear();
		exit_and_cleanup(desc);
		return;
	}

	ron_wheel_demand_s demand{};
	const bool mixed = _reply.update(&demand);
	const auto now = hrt_absolute_time();
	ron_control_sample_s sample{};
	const bool injected = _sim.update(&sample);
	const auto generation = ron_sim_generation();

	if (_generation != generation) {
		_pending = false;
		_generation = generation;
		_w = {};
		_guard = {};
		_shadow = {};
		if (generation) { updateParams(); }
	}

	if (_pending) {
		if (!mixed && generation && !injected && ron::fresh(now, _cycle.now, 3999)) { return; }
		_pending = false;
		if (!mixed || demand.timestamp != _cycle.now || !ron::fresh(now, demand.timestamp, 3999)
		    || (demand.valid && !ron::bounded_demand(_cycle.in, demand.right, demand.left))) {
			if (generation) { reply({}, 3, 0, {}); }
			else { fail_cycle(); }
			return;
		}
		finish_cycle(_cycle, {demand.right, demand.left}, demand.valid);
		return;
	}

	if (generation) {
		if (injected && sample.generation == generation && sample.timestamp > _sim_stamp
		    && ron::fresh(now, sample.timestamp, 3999)) {
			_sim_stamp = sample.timestamp;
			simulate(sample);
		}
		return;
	}

	if (mixed || injected) { return; }

	// The controller's own periodic wakeup samples the latest physical state.
	ron_drive_feedback_s w{};
	if (!_feedback.copy(&w) || !ron::fresh(now, w.timestamp, 8000) || !w.session
	    || (w.mode != uint8_t(ron::Session::Hardware) && w.mode != uint8_t(ron::Session::Shadow))) { return; }
	// Velocity bench commands belong to ActuatorTest and never enter torque control.
	if (w.command_mode == uint8_t(odrive_can::ControlMode::Velocity)) { return; }
	if (w.session != _w.session) {
		updateParams();
		_dwell = {};
		_cg = {};
		_guard = {};
		_shadow = {};
		_saw_disarm = false;
		_active_since = _balance_tick = 0;
		_reset_counter = 0;
	}
	_w = w;
	_state = static_cast<DriverState>(w.state);
	if (_state == DriverState::Active && !_active_since) { _active_since = now; }
	_fault_id = w.fault;
	_tick_start = now;
	_command = {};
	_command.session = w.session;
	_command.state = w.state;
	balance();
}

void RonController::balance()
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
	_command.timestamp = now;
	const auto gate = ron::gate(now, armed, status, _saw_disarm, _state == DriverState::Disarmed,
				    _state == DriverState::FaultLatched);
	const bool disarmed = gate == ron::Gate::Disarmed;

	if (disarmed) {
		_saw_disarm = true;
		_active_since = 0;
	}
	const bool active = _state == DriverState::Active;
	const int mode = _param_cg_mode.get();
	const auto authority = ron::authority(_param_balance.get(), _param_bal_shdw.get());
	const bool shadow = disarmed && authority == ron::Authority::Shadow;
	BalanceInput in = _tuning.input();
	const bool cg_valid = _cg.limits(_param_cg_lead.get(), _param_cg_ff.get(),
					_param_ext_v.get(), _param_ext_y.get())
			      && _param_cg_ff.get() <= in.limit * 0.25f
			      && _param_ext_v.get() <= in.speed_limit * 0.5f
			      && ron::Compensation::configured(mode, _param_cg_max.get(), _param_cg_slew.get(),
			      _param_cg_tmo.get());

	if (cg_valid && (mode == 1 || (active && mode == 2))) {
		_cg.update(now, mode == 2 ? _active_since : 0, elapsed, mode, _param_cg_max.get(),
			   _param_cg_slew.get(), _param_cg_tmo.get(), received ? &sample : nullptr);

	} else {
		_cg.reset();
	}

	const bool feedback = _w.ready && ron::feedback_valid(now, attitude.timestamp_sample, rates.timestamp_sample,
				_w.encoder_us[0], _w.encoder_us[1], elapsed);
	const matrix::Quatf q(attitude.q);
	const float norm = q.norm_squared();
	const bool valid_q = ron::finite_float(norm) && norm > 0.99f && norm < 1.01f;
	const matrix::Eulerf euler(valid_q ? q : matrix::Quatf(1.f, 0.f, 0.f, 0.f));
	ron_control_sample_s obs{};
	obs.lean = -euler.theta();
	obs.roll = euler.phi();
	obs.rate = -rates.xyz[1];
	obs.roll_rate = rates.xyz[0];
	obs.yaw_rate = rates.xyz[2];
	obs.right = _w.turns_s[0];
	obs.left = _w.turns_s[1];

	if (active && request.timestamp > _active_since && ron::fresh(now, request.timestamp, 100000)) {
		obs.speed_sp = request.speed_turns_s;
		obs.yaw_sp = request.yaw_rate;
	}

	// Local requests retain priority, including an explicit zero request.
	if (_cg.current && (shadow || (active && mode == 2))) {
		in.reaction = _cg.reaction;

		if (shadow || !(request.timestamp > _active_since && ron::fresh(now, request.timestamp, 100000))) {
			obs.speed_sp = _cg.speed;
			obs.yaw_sp = _cg.yaw;
		}
	}

	obs.cg = shadow ? _cg.target : _cg.applied;
	const BalanceOutput previous = shadow ? _shadow : BalanceOutput{_w.applied_nm[0], _w.applied_nm[1]};
	in = ron::assemble(in, obs, previous, elapsed, active || shadow);

	const bool enabled = authority == ron::Authority::Balance;
	const int sat_ms = _tuning.saturation_ms();
	const int run_ms = _tuning.runaway_ms();
	const bool protections = _tuning.protections();
	const bool settings = protections && cg_valid && _w.configured
				&& _param_control_mode.get() == static_cast<int32_t>(odrive_can::ControlMode::Torque)
				&& _param_command_timeout_ms.get() >= 40 && _param_watchdog_ms.get() <= 500
				&& _param_heartbeat_timeout_ms.get() >= 50 && _param_heartbeat_timeout_ms.get() <= 300
				&& _param_feedback_timeout_ms.get() >= 20 && _param_feedback_timeout_ms.get() <= 2000;
	_cycle = {in, attitude, rates, now, elapsed, mode, sat_ms, run_ms, gate,
				 active, shadow, cg_valid, feedback, valid_q, enabled, protections, settings};
	// Immediate faults never wait for an asynchronous reply.
	if (gate == ron::Gate::Fault || !feedback || !valid_q || !settings) {
		finish_cycle(_cycle, {}, false);
		return;
	}

	submit();
}

void RonController::simulate(const ron_control_sample_s &sample)
{
	if (sample.sequence == 0) {
		_shadow = {};
		_guard = {};
	}

	_cycle = {};
	_cycle.now = sample.timestamp;
	_cycle.elapsed = 4000; // Lockstep model time, independent of UART scheduling.
	_cycle.active = sample.sequence != 0;
	_cycle.sat_ms = _tuning.saturation_ms();
	_cycle.run_ms = _tuning.runaway_ms();
	_cycle.protections = _tuning.protections();
	_cycle.in = ron::assemble(_tuning.input(), sample, _shadow, _cycle.elapsed, _cycle.active);

	if (!_cycle.protections) { reply({}, 3, 0, {}); return; }
	submit();
}

void RonController::submit()
{
	_pending = true;
	if (!_effort.publish(ron::Controller::step(_cycle.in, _cycle.now))) {
		_pending = false;
		if (_generation) { reply({}, 3, 0, {}); }
		else { fail_cycle(); }
	}
}

void RonController::reply(BalanceOutput out, uint32_t trip, uint32_t warnings, const BalanceTerms &terms)
{
	if (!_generation || _generation != ron_sim_generation()) { return; }
	_shadow = trip ? BalanceOutput{} : out;
	ron_sim_reply_s r{};
	r.timestamp = _cycle.now;
	r.generation = _generation;
	r.right = _shadow.right;
	r.left = _shadow.left;
	r.trip = trip;
	r.warnings = warnings;
	r.terms[0] = terms.p;
	r.terms[1] = terms.d;
	r.terms[2] = terms.v;
	r.terms[3] = terms.turn;
	r.radius = _param_radius.get();
	r.track = _param_track.get();
	r.right_sign = _cycle.in.right_sign;
	r.left_sign = _cycle.in.left_sign;
	_sim_result.publish(r);
}

void RonController::finish_cycle(const ControlCycle &cycle, BalanceOutput out, bool valid)
{
	const auto &[in, attitude, rates, now, elapsed, mode, sat_ms, run_ms, original_gate,
		     active, shadow, cg_valid, feedback, valid_q, enabled, protections, settings] = cycle;
	const bool configured = enabled && settings;
	const bool upright = valid_q && valid;
	const bool evaluated = valid && protections && (_generation || ((active || shadow) && feedback && valid_q && cg_valid));
	BalanceTerms terms{};
	uint32_t warnings{};

	if (evaluated) {
		warnings = ron_guard(&in, &_guard, &terms, static_cast<uint32_t>(elapsed), sat_ms, run_ms);

	} else {
		_guard = {};
	}

	if (_generation) {
		const uint32_t trip = !evaluated ? 3u : ((warnings & 12u) ? 4u : 0u);
		reply(out, trip, warnings, terms);
		return;
	}

	actuator_armed_s armed{};
	vehicle_status_s status{};
	_armed_sub.copy(&armed);
	_status_sub.copy(&status);
	const auto check = hrt_absolute_time();
	const auto gate = ron::gate(check, armed, status, _saw_disarm, _state == DriverState::Disarmed,
				    _state == DriverState::FaultLatched);
	const bool disarmed = gate == ron::Gate::Disarmed;
	if (gate != original_gate || (shadow && !ron::disarmed(check, armed, status))
	    || (disarmed && _state != DriverState::Disarmed)
	    || !ron::fresh(check, now, 3999)) {
		fail_cycle();
		return;
	}
	_shadow = (shadow && evaluated) ? out : BalanceOutput{};
	const bool both_idle = _w.both_idle;
	if (disarmed) {
		const bool clear = !armed.kill && !armed.termination && !armed.lockdown && !armed.in_esc_calibration_mode
				   && !status.failsafe && status.nav_state == vehicle_status_s::NAVIGATION_STATE_MANUAL
				   && attitude.quat_reset_counter == _reset_counter;
		_dwell.update(now, clear && configured && feedback && upright && both_idle, _param_dwell.get());
		_reset_counter = attitude.quat_reset_counter;

	} else if (gate == ron::Gate::Wait || _state == DriverState::FaultLatched) {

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
		_command.authorized = true;
		_command.right = out.right;
		_command.left = out.left;
	}

	if (_state == DriverState::FaultLatched) {
		_dwell = {};
		_cg.reset();
	}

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
		report.right_torque = _w.applied_nm[0];
		report.left_torque = _w.applied_nm[1];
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
	auto &t = _command.trace;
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
	t.right_sent = _w.applied_nm[0];
	t.left_sent = _w.applied_nm[1];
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
	_command.fault = _fault_id;
	_command.dt = in.dt;
	_command.gate = static_cast<uint8_t>(gate);
	_command.valid_until = math::min(now + 3999, math::min(attitude.timestamp_sample + 30000, rates.timestamp_sample + 16000));
	_commands.publish(_command);
}
