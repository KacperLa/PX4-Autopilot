#pragma once

#include "Balance.hpp"
#include "BalanceGate.hpp"
#include <cmath>

namespace ron
{
// Two zero-mean six-second multisines separated by a quiet interval. Only
// the local clock and a fixed amplitude bound determine the test demand.
class BalanceCapture
{
public:
	enum Phase : uint8_t { Waiting, Ready, Baseline, Fit, Quiet, Check, Settle, Complete, Cancelled };
	static constexpr uint64_t Duration = 16000000;
	Phase phase() const { return _phase; }
	uint16_t elapsed_ms() const { return _elapsed_ms; }

	template<typename Manual>
	float update(uint64_t now, uint64_t since, bool allowed, const Manual &m, const BalanceInput &in,
		     float right_turns, float left_turns)
	{
		if (_phase == Complete || _phase == Cancelled) { return 0.f; }

		// AUX5/6 form one binary request on the selected Ron companion
		// stream. They never specify magnitude, frequency or direction.
		const bool centered = m.valid && m.data_source == Manual::SOURCE_MAVLINK_0
				      && m.source_system_id == 1 && m.source_component_id == 191
				      && m.timestamp_sample > since && since && fresh(now, m.timestamp_sample, 100000)
				      && fabsf(m.pitch) <= 0.f && fabsf(m.yaw) <= 0.f && fabsf(m.roll) <= 0.f && m.buttons == 0;
		const bool held = centered && fabsf(m.aux5 - .731f) < .0001f && fabsf(m.aux6 + .619f) < .0001f;
		const bool released = centered && fabsf(m.aux5) <= 0.f && fabsf(m.aux6) <= 0.f;
		const float speed = fminf(.35f, .5f * in.speed_limit);
		const bool quiet = fabsf(in.lean - in.trim) < .04f && fabsf(in.lean) < .8f * in.tilt
				   && fabsf(in.roll) < .08f && fabsf(in.rate) < .35f
				   && fabsf(in.roll_rate) < .35f && fabsf(in.yaw_rate) < .3f
				   && fabsf(in.right) < speed && fabsf(in.left) < speed
				   && fabsf(in.prev_right) < .6f * in.limit && fabsf(in.prev_left) < .6f * in.limit
				   && fabsf(in.speed_sp) <= 0.f && fabsf(in.yaw_sp) <= 0.f && fabsf(in.cg) <= 0.f && fabsf(in.reaction) <= 0.f
				   && in.dt > 0.f && in.dt <= .008f && fabsf(right_turns) < 1.e6f && fabsf(left_turns) < 1.e6f;

		if (!allowed || !quiet || (!released && !held)
		    || (_last && (m.timestamp_sample < _last || m.timestamp_sample - _last > 100000))) {
			return stop();
		}

		_last = m.timestamp_sample;

		if (released) {
			if (_start) { return stop(); }
			if (!_neutral) { _neutral = now; }
			if (now - _neutral >= 500000) { _phase = Ready; }
			return 0.f;
		}

		if (!_start) {
			if (_phase != Ready) { return stop(); }
			_start = now;
			_right = right_turns;
			_left = left_turns;
		}

		if (fabsf(right_turns - _right) >= .2f || fabsf(left_turns - _left) >= .2f || now < _start) {
			return stop();
		}

		const uint64_t t = now - _start;
		_elapsed_ms = t < Duration ? t / 1000 : Duration / 1000;
		_phase = t < 1000000 ? Baseline : t < 7000000 ? Fit : t < 9000000 ? Quiet :
			 t < 15000000 ? Check : t < Duration ? Settle : Complete;
		if (_phase != Fit && _phase != Check) { return 0.f; }

		const float amplitude = fminf(.02f, fminf(.03f * in.limit, .015f * in.slew));
		const float x = static_cast<float>(t - (_phase == Fit ? 1000000 : 9000000)) * (6.2831853f / 6000000.f);
		const float wave = _phase == Fit ? .5f * sinf(2.f * x) + .3f * sinf(7.f * x) + .2f * sinf(17.f * x)
				   : .5f * sinf(3.f * x) + .3f * sinf(8.f * x) + .2f * sinf(19.f * x);
		return amplitude * wave;
	}

private:
	float stop()
	{
		_phase = _start ? Cancelled : Waiting;
		_last = _neutral = 0;
		return 0.f;
	}

	Phase _phase{Waiting};
	uint16_t _elapsed_ms{};
	uint64_t _start{}, _neutral{}, _last{};
	float _right{}, _left{};
};
}
