#pragma once
#include "BalanceGate.hpp"
#include <cmath>

namespace ron
{
// Axle position relative to the current odometry segment. Never chase an
// old target after slipping, losing odometry, or being moved by hand.
class Hold
{
public:
	template<class Odom>
	float speed(uint64_t now, const Odom &o, float radius, float gain, float limit)
	{
		if (_lost || !fresh(now, o.timestamp_sample, 30000) || !o.valid || !o.segment_start
		    || !std::isfinite(o.x_m) || !std::isfinite(o.y_m) || !std::isfinite(o.yaw_rad)
		    || !std::isfinite(o.speed_m_s) || !(fabsf(o.yaw_residual_rad) < 0.03f)
		    || !(_segment == 0 || _segment == o.segment_start)
		    || !(radius > 0.f && radius <= 1.f && gain > 0.f && gain <= 1.f && limit > 0.f)) {
			_lost = true;
			return 0.f;
		}

		_segment = o.segment_start;

		if (!_anchored) {
			// Capture only after a quarter second below 2 cm/s.
			if (fabsf(o.speed_m_s) > 0.02f) { _still = 0; return 0.f; }
			if (!_still) { _still = now; }
			if (now - _still < 250000) { return 0.f; }

			_x = o.x_m;
			_y = o.y_m;
			_anchored = true;
		}

		const float dx = _x - o.x_m;
		const float dy = _y - o.y_m;

		// Never navigate back to a remote point. Only correct along the axle's
		// forward direction, with a 5 mm deadband and a 3 cm/s speed cap.
		if (dx * dx + dy * dy > 0.10f * 0.10f) {
			_lost = true;
			return 0.f;
		}

		const float error = dx * cosf(o.yaw_rad) + dy * sinf(o.yaw_rad);
		const float circumference = 6.2831853f * radius;
		const float cap = fminf(0.03f / circumference, 0.1f * limit);
		return fabsf(error) < 0.005f ? 0.f : fmaxf(-cap, fminf(cap, gain * error / circumference));
	}

	bool anchored() const { return _anchored && !_lost; }
private:
	uint64_t _segment{}, _still{};
	float _x{}, _y{};
	bool _lost{}, _anchored{};
};
}
