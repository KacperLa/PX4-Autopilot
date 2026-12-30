#pragma once
#include "BalanceGate.hpp"
#include <cmath>

namespace ron
{
// Bounded outer-loop velocity feedforward + PI lean offset for carpet driving.
// Never shifts PX4's raw tilt cutoffs; resets whenever manual drive is inactive.
class DriveTrim
{
public:
	void reset()
	{
		_int_lean = 0.f;
		_drive_lean = 0.f;
	}

	float update(bool active, float dt, float speed_sp, float speed_meas,
		     float lean, float trim, float tilt, bool saturated,
		     float kff, float ki)
	{
		if (!active || !finite_float(dt) || !(dt > 0.f && dt <= 0.012f)
		    || !finite_float(speed_sp) || !finite_float(speed_meas)
		    || !finite_float(lean) || !finite_float(trim) || !finite_float(tilt)
		    || !finite_float(kff) || !finite_float(ki)
		    || kff < 0.f || kff > 0.25f || ki < 0.f || ki > 0.50f) {
			reset();
			return 0.f;
		}

		if (kff <= 0.f && ki <= 0.f) {
			reset();
			return 0.f;
		}

		// Keep trim + drive_lean at least 0.05 rad (~2.9 deg) inside +/-tilt,
		// and never exceed +/-0.18 rad (~10.3 deg) of commanded lean offset.
		const float pos_max = fminf(0.18f, fmaxf(0.f, tilt - 0.05f - trim));
		const float neg_max = fminf(0.18f, fmaxf(0.f, tilt - 0.05f + trim));
		const float int_pos = fminf(0.14f, pos_max);
		const float int_neg = fminf(0.14f, neg_max);

		float lean_ff = 0.f;

		if (fabsf(speed_sp) > 0.01f) {
			lean_ff = fmaxf(-neg_max, fminf(pos_max, kff * speed_sp));
			const float vel_err = speed_sp - speed_meas;
			const float pre = lean_ff + _int_lean;
			const bool push_pos = vel_err > 0.f;
			const bool push_neg = vel_err < 0.f;
			const bool at_pos = (pre >= pos_max - 1e-4f) || (lean > tilt - 0.05f);
			const bool at_neg = (pre <= -neg_max + 1e-4f) || (lean < -(tilt - 0.05f));
			const bool sat_outward = saturated
						 && ((push_pos && _int_lean >= 0.f) || (push_neg && _int_lean <= 0.f));
			const bool blocked = sat_outward || (push_pos && at_pos) || (push_neg && at_neg);

			if (ki > 0.f && !blocked) {
				_int_lean = fmaxf(-int_neg, fminf(int_pos, _int_lean + ki * vel_err * dt));
			}

		} else {
			// Stick released: drop feedforward and rapidly bleed integrator (tau = 0.20 s).
			const float decay = fmaxf(0.f, 1.f - dt / 0.20f);
			_int_lean *= decay;

			if (fabsf(_int_lean) < 1e-4f) {
				_int_lean = 0.f;
			}
		}

		_drive_lean = fmaxf(-neg_max, fminf(pos_max, lean_ff + _int_lean));
		return _drive_lean;
	}

	float drive_lean() const { return _drive_lean; }
	float integral() const { return _int_lean; }

private:
	float _int_lean{};
	float _drive_lean{};
};
}
