#pragma once
#include "Balance.hpp"

#include "BalanceCg.hpp"
#include "BalanceGate.hpp"
namespace ron
{
// Only PX4's selected input may steer. Require a fresh centered sample
// on entry, after a source change, and after an interruption.
struct ManualSteering {
	uint64_t last{};
	uint32_t system{};
	uint8_t component{}, source{};

	template<typename Manual>
	void apply(BalanceInput &in, const Manual &m, uint64_t now, uint64_t since)
	{
		in.speed_sp = in.yaw_sp = 0.f;
		if (!since || !m.valid || !m.data_source || m.timestamp_sample <= since
		    || !fresh(now, m.timestamp_sample, 100000) || !finite_float(m.pitch) || !finite_float(m.yaw)
		    || fabsf(m.pitch) > 1.f || fabsf(m.yaw) > 1.f) {
			last = 0;
			return;
		}

		if (!last || last <= since || m.timestamp_sample < last || m.timestamp_sample - last > 100000
		    || source != m.data_source || system != m.source_system_id || component != m.source_component_id) {
			last = 0;
			if (fabsf(m.pitch) > 0.02f || fabsf(m.yaw) > 0.02f) { return; }
			source = m.data_source;
			system = m.source_system_id;
			component = m.source_component_id;
		}

		last = m.timestamp_sample;
		if (fabsf(m.pitch) > 0.02f) { in.speed_sp = m.pitch * fminf(10.f, in.speed_limit * 0.5f); }
		if (fabsf(m.yaw) > 0.02f) { in.yaw_sp = m.yaw * 2.f; }
	}
};

// Named copies tolerate uORB field reordering.
template<typename To, typename From>
void copy_limits(To &to, const From &from)
{
	to.limit = from.limit;
	to.slew = from.slew;
	to.right_sign = from.right_sign;
	to.left_sign = from.left_sign;
	to.prev_right = from.prev_right;
	to.prev_left = from.prev_left;
	to.dt = from.dt;
	to.active = from.active;
}

template<typename Sample>
inline BalanceInput assemble(BalanceInput in, const Sample &sample, BalanceOutput previous,
			     uint32_t elapsed, bool active)
{
	in.lean = sample.lean;
	in.roll = sample.roll;
	in.rate = sample.rate;
	in.roll_rate = sample.roll_rate;
	in.yaw_rate = sample.yaw_rate;
	in.right = sample.right;
	in.left = sample.left;
	in.cg = sample.cg;
	in.speed_sp = 0.f;
	in.yaw_sp = 0.f;
	in.prev_right = previous.right;
	in.prev_left = previous.left;
	in.dt = static_cast<float>(elapsed) * 1e-6f;
	in.active = active;
	return in;
}

inline bool bounded_demand(const BalanceInput &in, float right, float left)
{
	if (!finite_float(right) || !finite_float(left) || !finite_float(in.dt)
	    || !finite_float(in.slew) || !finite_float(in.limit) || !finite_float(in.prev_right)
	    || !finite_float(in.prev_left)) { return false; }
	if (!in.active) { return right <= 0.f && right >= 0.f && left <= 0.f && left >= 0.f; }

	const float step = in.dt * in.slew + 0.00002f;
	return right >= -in.limit && right <= in.limit && left >= -in.limit && left <= in.limit
	       && right >= in.prev_right - step && right <= in.prev_right + step
	       && left >= in.prev_left - step && left <= in.prev_left + step;
}
}
