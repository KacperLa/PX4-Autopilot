#pragma once
#include "ControlSample.hpp"
namespace ron
{
// The driver validates independently using its actual previous CAN setpoints.
template<class Command>
bool current_command(const Command &cmd, uint64_t now, uint64_t session, uint64_t previous, uint8_t state, Gate gate)
{
	return session && cmd.session == session && cmd.timestamp > previous && cmd.timestamp >= session
	       && fresh(now, cmd.timestamp, 3999) && cmd.state == state && cmd.gate == uint8_t(gate);
}

template<class Command>
bool safe_torque(const Command &cmd, uint64_t now, float right, float left, float limit, float slew, bool active)
{
	BalanceInput bounds{};
	bounds.limit = limit;
	bounds.slew = slew;
	bounds.prev_right = right;
	bounds.prev_left = left;
	bounds.dt = cmd.dt;
	bounds.active = active;
	return cmd.authorized && !cmd.fault && now <= cmd.valid_until && cmd.dt > 0.f && cmd.dt <= 0.012f
	       && bounded_demand(bounds, cmd.right, cmd.left);
}
}
