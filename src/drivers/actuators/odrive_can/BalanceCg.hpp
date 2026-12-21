#pragma once

#include "BalanceGate.hpp"
#include <cmath>
#include <cstring>

namespace ron
{
// Bit-level check remains valid with firmware fast-math flags.
inline bool finite_float(float x)
{
	uint32_t bits;
	memcpy(&bits, &x, sizeof(bits));
	return (bits & 0x7f800000U) != 0x7f800000U;
}

struct Compensation {
	uint64_t echoes[24]{};
	unsigned cursor{0};
	uint64_t accepted{0};
	uint32_t rejected{0};
	float target{0.f};
	float applied{0.f};
	bool current{false};
	float velocity{}, reaction{}, payload{}, confidence{}, speed{}, yaw{};
	float lead{}, ff_cap{}, speed_cap{}, yaw_cap{};

	bool limits(float horizon, float ff, float v, float w)
	{
		if (!finite_float(horizon) || !finite_float(ff) || !finite_float(v) || !finite_float(w)
		    || horizon < 0.f || horizon > 0.1f || ff < 0.f || ff > 5.f
		    || v < 0.f || v > 10.f || w < 0.f || w > 2.f) { return false; }

		lead = horizon;
		ff_cap = ff;
		speed_cap = v;
		yaw_cap = w;
		return true;
	}

	void remember(uint64_t stamp)
	{
		echoes[cursor++ % 24] = stamp;
	}

	void reset()
	{
		accepted = 0;
		target = 0.f;
		applied = 0.f;
		current = false;
		velocity = reaction = payload = confidence = speed = yaw = 0.f;
	}

	static bool configured(int mode, float limit, float slew, int timeout_ms)
	{
		return mode == 0 || ((mode == 1 || mode == 2) && finite_float(limit) && limit > 0.f && limit <= 0.1f
				     && finite_float(slew) && slew >= 0.01f && slew <= 0.5f
				     && timeout_ms >= 100 && timeout_ms <= 400);
	}

	template<class Sample>
	void update(uint64_t now, uint64_t since, uint64_t dt_us, int mode, float limit, float slew,
		    int timeout_ms, const Sample *sample)
	{
		if (!mode || !configured(mode, limit, slew, timeout_ms)) {
			reset();
			return;
		}

		const uint64_t ttl = static_cast<uint64_t>(timeout_ms) * 1000;

		if (sample) {
			const auto &s = *sample;
			bool issued = false;

			for (auto stamp : echoes) {
				issued |= stamp == s.echo;
			}

			if (issued && s.echo > since && s.echo > accepted && fresh(now, s.echo, ttl)
			    && s.timestamp >= s.echo && s.timestamp <= now
			    && finite_float(s.forward) && finite_float(s.height)
			    && finite_float(s.cg_velocity) && fabsf(s.cg_velocity) <= 2.f
			    && finite_float(s.reaction) && fabsf(s.reaction) <= ff_cap
			    && finite_float(s.payload_kg) && s.payload_kg >= 0.f && s.payload_kg <= 100.f
			    && finite_float(s.confidence) && s.confidence >= 0.8f && s.confidence <= 1.f
			    && finite_float(s.speed) && fabsf(s.speed) <= speed_cap
			    && finite_float(s.yaw) && fabsf(s.yaw) <= yaw_cap
			    && fabsf(s.forward) <= 0.5f && s.height >= 0.05f && s.height <= 3.f) {
				// Moving mass forward requires the body to lean backward.
				target = fmaxf(-limit, fminf(limit, -atan2f(s.forward + lead * s.cg_velocity, s.height)));
				velocity = s.cg_velocity;
				reaction = s.reaction;
				payload = s.payload_kg;
				confidence = s.confidence;
				speed = s.speed;
				yaw = s.yaw;
				accepted = s.echo;

			} else {
				++rejected;
			}
		}

		current = accepted > since && fresh(now, accepted, ttl);

		if (!current) {
			target = 0.f;
			velocity = reaction = payload = confidence = speed = yaw = 0.f;
		}

		const float step = slew * static_cast<float>(dt_us > 12000 ? 12000 : dt_us) * 1.e-6f;
		applied = mode == 2 ? applied + fmaxf(-step, fminf(step, target - applied)) : 0.f;
	}
};

struct Dwell {
	uint64_t start{0};
	bool ready{false};

	bool update(uint64_t now, bool steady, int milliseconds)
	{
		if (!steady || milliseconds < 250 || milliseconds > 2000) {
			start = 0;
			ready = false;

		} else if (start == 0) {
			start = now;

		} else {
			ready = now - start >= static_cast<uint64_t>(milliseconds) * 1000;
		}

		return ready;
	}
};
} // namespace ron
