#pragma once
#include "BalanceGate.hpp"

#include <cmath>
#include <cstdint>

namespace ron
{
// Diagnostic only. Estimate signed drive-native turns/s over the preceding
// 40 ms using encoder receive times, never the driver publication interval.
class WheelVelocity
{
public:
	float update(uint64_t now, uint64_t stamp, float turns)
	{
		if (!stamp || stamp > now || now - stamp > MaxAgeUs || !std::isfinite(turns)) {
			_count = 0;
			return NAN;
		}

		if (_count && stamp == _samples[0].stamp) {
			return _velocity;
		}

		if (_count && (stamp < _samples[0].stamp || stamp - _samples[0].stamp > WindowUs + ToleranceUs)) {
			_count = 0;
		}

		_velocity = NAN;
		uint64_t best = ToleranceUs + 1;

		for (unsigned i = _count; i > 0; --i) {
			const Sample &old = _samples[i - 1];
			const uint64_t dt = stamp - old.stamp;
			const uint64_t error = dt > WindowUs ? dt - WindowUs : WindowUs - dt;

			if (error < best) {
				best = error;
				_velocity = (turns - old.turns) * 1e6f / static_cast<float>(dt);
			}

			if (i < Capacity) {
				_samples[i] = old;
			}
		}

		_samples[0] = {stamp, turns};

		if (_count < Capacity) {
			++_count;
		}

		return _velocity;
	}

private:
	static constexpr uint64_t WindowUs = 40000;
	static constexpr uint64_t ToleranceUs = 6000; // Half a nominal 10 ms encoder period plus jitter.
	static constexpr uint64_t MaxAgeUs = EncoderControlAgeUs; // Match physical feedback freshness.
	static constexpr unsigned Capacity = 16; // Covers the window even at the 250 Hz driver rate.
	struct Sample {
		uint64_t stamp;
		float turns;
	};
	Sample _samples[Capacity]{};
	unsigned _count{};
	float _velocity{NAN};
};
}
