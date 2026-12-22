#pragma once
#include "CANSimple.hpp"
#include <cmath>

namespace ron
{
struct WheelJournal {
	float queued[2]{NAN, NAN};
	uint8_t written{}, failed{}, idle{}, mode{};

	void record(unsigned axis, const odrive_can::Frame &frame, bool ok)
	{
		using namespace odrive_can;
		const uint8_t bit = 1u << axis;
		const Command cmd = command(frame.id);
		if (!ok) { failed |= bit; }

		if (cmd == Command::SetInputTorque || cmd == Command::SetInputVelocity) {
			mode = cmd == Command::SetInputTorque ? 1 : 2;
			if (ok) {
				queued[axis] = get_le<float>(frame.data);
				written |= bit;
			}
		} else if (ok && cmd == Command::SetAxisRequestedState &&
			   get_le<uint32_t>(frame.data) == static_cast<uint32_t>(AxisState::Idle)) {
			idle |= bit;
		}
	}
};

struct Bench {
	uint64_t opened{}, started{}, expires{}, last{};
	float value{};
	uint8_t motor{}, phase{}, stop{}, reserved{};
};
static_assert(sizeof(Bench) == 40, "bench ABI");
extern "C" void ron_test_request(Bench *, uint64_t, uint64_t, uint32_t, float, uint32_t);
extern "C" uint32_t ron_test_step(Bench *, uint64_t, uint32_t, uint32_t, uint32_t);

template<class Armed, class Status>
bool test_allowed(const Armed &a, const Status &s)
{
	return !a.armed && !a.kill && !a.lockdown && !a.termination && !a.in_esc_calibration_mode
	       && !s.failsafe && (!s.safety_button_available || s.safety_off)
	       && s.arming_state == Status::ARMING_STATE_DISARMED;
}
}
