#pragma once
#include "Balance.hpp"

#include "BalanceCg.hpp"
namespace ron
{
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
	in.speed_sp = sample.speed_sp;
	in.yaw_sp = sample.yaw_sp;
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
