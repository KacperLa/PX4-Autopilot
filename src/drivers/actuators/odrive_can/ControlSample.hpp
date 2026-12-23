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

template<typename To, typename From>
void copy_sample(To &to, const From &from)
{
	copy_limits(to, from);
	to.lean = from.lean;
	to.roll = from.roll;
	to.rate = from.rate;
	to.yaw_rate = from.yaw_rate;
	to.right = from.right;
	to.left = from.left;
	to.speed_sp = from.speed_sp;
	to.yaw_sp = from.yaw_sp;
	to.kp = from.kp;
	to.kd = from.kd;
	to.kv = from.kv;
	to.ky = from.ky;
	to.trim = from.trim;
	to.speed_limit = from.speed_limit;
	to.tilt = from.tilt;
	to.rate_limit = from.rate_limit;
	to.roll_rate = from.roll_rate;
	to.cg = from.cg;
	to.reaction = from.reaction;
}
}

namespace ron
{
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
