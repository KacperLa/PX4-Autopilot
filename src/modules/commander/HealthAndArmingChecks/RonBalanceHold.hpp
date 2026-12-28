#pragma once
#include <cstdint>

// Ron owns both wheels in an active hardware balance session. Its Hold
// objective is zero wheel motion, independent of Navigator or global pose.
// Do not grant arming, change other modes, or alter the failsafe flags
// reporting missing estimates. Attitude and rate requirements still apply.
template<class Status, class Balance, class Flags>
void ron_balance_requirements(uint64_t now, const Status &s, const Balance &b, Flags &flags)
{
	constexpr uint8_t required = 1u | 4u | 32u; // feedback, balance, automatic Hold
	constexpr uint64_t max_age = 100000; // five balance reports
	if (s.vehicle_type != Status::VEHICLE_TYPE_ROVER || s.in_transition_mode
	    || s.arming_state != Status::ARMING_STATE_ARMED || !s.armed_time || b.timestamp <= s.armed_time
	    || b.timestamp > now || now - b.timestamp > max_age || b.state != 2 || b.fault
	    || (b.flags & required) != required) {
		return;
	}

	constexpr uint32_t other_modes = ~(1u << Status::NAVIGATION_STATE_AUTO_LOITER);
	// UserModeIntention retains the previous arming mode for disarm.
	flags.mode_req_prevent_arming |= ~other_modes;
	flags.mode_req_global_position &= other_modes;
	flags.mode_req_local_position &= other_modes;
	flags.mode_req_local_alt &= other_modes;
}
