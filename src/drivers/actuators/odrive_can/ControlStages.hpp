#pragma once
#include "ControlSample.hpp"
#include <uORB/topics/ron_control_sample.h>
#include <uORB/topics/ron_effort.h>
#include <uORB/topics/ron_wheel_demand.h>

namespace ron
{
struct Controller {
	using Input = ron_control_sample_s;
	using Output = ron_effort_s;
	static auto input() { return ORB_ID(ron_control_sample); }
	static auto output() { return ORB_ID(ron_effort); }
	static Output step(const Input &sample)
	{
		BalanceInput in{};
		copy_sample(in, sample);
		BalanceEffort effort{};
		Output out{};
		out.timestamp = sample.timestamp;
		copy_limits(out, in);
		out.valid = ron_demand(&in, &effort);
		out.common = effort.common;
		out.turn = effort.turn;
		return out;
	}
};

struct Mixer {
	using Input = ron_effort_s;
	using Output = ron_wheel_demand_s;
	static auto input() { return ORB_ID(ron_effort); }
	static auto output() { return ORB_ID(ron_wheel_demand); }
	static Output step(const Input &effort)
	{
		BalanceInput limits{};
		copy_limits(limits, effort);
		const BalanceEffort request{effort.common, effort.turn};
		BalanceOutput wheels{};
		Output out{};
		out.timestamp = effort.timestamp;
		out.valid = effort.valid && ron_allocate(&limits, &request, &wheels);
		out.right = wheels.right;
		out.left = wheels.left;
		return out;
	}
};
}
