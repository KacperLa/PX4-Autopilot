#include "ODriveCAN.hpp"
#include "BalanceGate.hpp"
#include <matrix/matrix/math.hpp>

void ODriveCAN::balance()
{
	actuator_armed_s armed{};
	vehicle_status_s status{};
	vehicle_attitude_s attitude{};
	vehicle_angular_velocity_s rates{};
	ron_balance_setpoint_s request{};

	_armed_sub.copy(&armed);
	_status_sub.copy(&status);
	_attitude_sub.copy(&attitude);
	_rate_sub.copy(&rates);
	_request_sub.copy(&request);
	const hrt_abstime now = hrt_absolute_time();
	const hrt_abstime elapsed = now - _balance_tick;
	if (_balance_tick != 0 && elapsed > _peak_interval) {
		_peak_interval = elapsed;
	}

	_balance_tick = now;
	const auto gate = ron::gate(now, armed, status, _saw_disarm, _state == DriverState::Disarmed,
				    _state == DriverState::FaultLatched);

	if (gate == ron::Gate::Disarmed) {
		if (_state != DriverState::Disarmed || now - _last_idle_command >= IdleRepeatUs) {
			send_zero_and_idle();
		}

		_state = DriverState::Disarmed;
		_saw_disarm = true;
		_armed_since = 0;
		_last_output_update = now;
		strncpy(_fault_reason, "none", sizeof(_fault_reason));

		if (_parameter_update_sub.updated()) {
			parameter_update_s update{};
			_parameter_update_sub.copy(&update);
			const auto right = configured_node(0);
			const auto left = configured_node(1);
			updateParams();

			if (configured_node(0) != right || configured_node(1) != left) {
				_axes[0] = Axis{};
				_axes[1] = Axis{};
			}
		}

		return;
	}

	if (gate == ron::Gate::Wait || _state == DriverState::FaultLatched) {
		if (now - _last_idle_command >= IdleRepeatUs) {
			send_zero_and_idle();
		}

		return;
	}

	if (gate != ron::Gate::Run) {
		enter_fault("balance arming or mode interlock");
		return;
	}

	if (_param_balance.get() != 1 || !configuration_valid() ||
		_param_control_mode.get() != static_cast<int32_t>(odrive_can::ControlMode::Torque) ||
		_param_watchdog_ms.get() > 500 || _param_heartbeat_timeout_ms.get() > 300) {
		enter_fault("balance requires configured torque mode");
		return;
	}

	if (!ron::feedback_valid(now, attitude.timestamp_sample, rates.timestamp_sample,
				 _axes[0].encoder_timestamp, _axes[1].encoder_timestamp, elapsed)) {
		enter_fault("stale balance feedback or late tick");
		return;
	}

	if (_state == DriverState::Disarmed) {
		for (const Axis &axis : _axes) {
			if (axis.heartbeat.axis_state != static_cast<uint8_t>(odrive_can::AxisState::Idle)) {
				enter_fault("expected both axes idle before entry");
				return;
			}
		}
	}

	if (_armed_since == 0) {
		_armed_since = now;
		_reset_counter = attitude.quat_reset_counter;
	}

	const matrix::Quatf q(attitude.q);
	const float norm = q.norm_squared();

	if (!(norm > 0.99f && norm < 1.01f) || attitude.quat_reset_counter != _reset_counter) {
		enter_fault("attitude invalid or reset");
		return;
	}

	const matrix::Eulerf euler(q);
	BalanceInput in{};
	in.lean = -euler.theta();
	in.roll = euler.phi();
	in.rate = -rates.xyz[1];
	in.yaw_rate = rates.xyz[2];
	in.right = _axes[0].encoder.velocity_turns_s;
	in.left = _axes[1].encoder.velocity_turns_s;

	// No external reference is needed to balance. Ignore pre-arm and expired commands.
	if (request.timestamp > _armed_since && ron::fresh(now, request.timestamp, 100000)) {
		in.speed_sp = request.speed_turns_s;
		in.yaw_sp = request.yaw_rate;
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
	in.active = _state == DriverState::Active;
	BalanceOutput out{};

	if (!ron_balance_step(&in, &out)) {
		enter_fault("balance limits or unconfigured gains");
		return;
	}

	_last_control_update = now;
	drive(now, out.right, out.left);
}
