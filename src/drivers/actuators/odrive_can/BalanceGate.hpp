#pragma once

#include <cstdint>

// The two commander topics are published separately. A disagreement while
// disarmed must never request torque or turn a transient into a false rearm.
namespace ron
{
enum class Gate { Disarmed, Wait, Run, Fault };

inline constexpr uint8_t PreflightDisarm = 13;

inline bool recoverable_stop(uint8_t id)
{
	return id == 5 || id == PreflightDisarm;
}

template<class Armed, class Status>
bool preflight_disarm(const Armed &armed, const Status &status)
{
	return !armed.kill && !armed.termination && !armed.lockdown && !armed.in_esc_calibration_mode
	       && !status.failsafe && status.nav_state == Status::NAVIGATION_STATE_MANUAL
	       && status.latest_disarming_reason == Status::ARM_DISARM_REASON_PREFLIGHT_INACTION;
}

// Encoded as two independent parameters so a partial update cannot enable
// output while shadow is selected. Invalid combinations fail closed.
enum class Authority { Off, Shadow, Balance };

inline Authority authority(int enable, int shadow)
{
	if (enable == 1 && shadow == 0) { return Authority::Balance; }
	if (enable == 0 && shadow == 1) { return Authority::Shadow; }
	return Authority::Off;
}

inline bool fresh(uint64_t now, uint64_t stamp, uint64_t age)
{
	return stamp != 0 && stamp <= now && now - stamp <= age;
}

template<class Armed, class Status>
Gate gate(uint64_t now, const Armed &armed, const Status &status, bool saw_disarm, bool idle, bool latched, bool balancing = false)
{
	const bool valid = fresh(now, armed.timestamp, 750000) && fresh(now, status.timestamp, 750000);

	if (valid && !armed.armed && status.arming_state == Status::ARMING_STATE_DISARMED) {
		return Gate::Disarmed;
	}

	if (latched || armed.kill || armed.termination || armed.lockdown || armed.in_esc_calibration_mode
	    || status.failsafe || !saw_disarm || !valid) {
		return Gate::Fault;
	}

	if (!armed.armed || status.arming_state != Status::ARMING_STATE_ARMED) {
		return idle ? Gate::Wait : Gate::Fault;
	}

	// Hold may continue an existing balance session, never start one.
	if (balancing && !idle && status.nav_state == Status::NAVIGATION_STATE_AUTO_LOITER) {
		return Gate::Run;
	}
	return status.nav_state == Status::NAVIGATION_STATE_MANUAL ? Gate::Run : Gate::Fault;
}

// Link liveness may use a longer timeout. Motion requires fresh encoder data.
inline constexpr uint64_t EncoderControlAgeUs = 30000;

inline bool encoder_fresh(uint64_t now, uint64_t stamp)
{
	return fresh(now, stamp, EncoderControlAgeUs);
}

inline bool feedback_valid(uint64_t now, uint64_t attitude, uint64_t rates, uint64_t right, uint64_t left, uint64_t dt)
{
	return fresh(now, attitude, 30000) && fresh(now, rates, 16000) && encoder_fresh(now, right)
	       && encoder_fresh(now, left) && dt > 0 && dt <= 12000;
}
} // namespace ron
