#pragma once
#include "Balance.hpp"
#include <px4_platform_common/module_params.h>

namespace ron
{
// Read once per session. Sensor packets never supply gains or limits.
class BalanceTuning final : public ModuleParams
{
public:
	explicit BalanceTuning(ModuleParams *parent) : ModuleParams(parent) {}
	void refresh() { updateParams(); }

	BalanceInput input() const
	{
		BalanceInput in{};
		in.kp = _param_kp.get();
		in.kd = _param_kd.get();
		in.kv = _param_kv.get();
		in.ky = _param_ky.get();
		in.ky_ff = _param_kyff.get();
		in.trim = _param_trim.get();
		in.deadzone = _param_deadzone.get();
		in.limit = _param_max_torque.get();
		in.slew = _param_torque_slew.get();
		in.speed_limit = _param_speed_limit.get();
		in.right_sign = _param_right_sign.get();
		in.left_sign = _param_left_sign.get();
		in.tilt = _param_tilt.get();
		in.rate_limit = _param_rate_limit.get();
		return in;
	}

	float kff() const { return _param_kff.get(); }
	float ki() const { return _param_ki.get(); }
	int32_t saturation_ms() const { return _param_bal_sat.get(); }
	int32_t runaway_ms() const { return _param_bal_run.get(); }
	bool protections() const
	{
		const float ff = kff();
		const float ki_val = ki();
		return saturation_ms() >= 100 && saturation_ms() <= 2000 && runaway_ms() >= 60 && runaway_ms() <= 500
		       && ff >= 0.f && ff <= 0.25f && ki_val >= 0.f && ki_val <= 0.50f;
	}

private:
	DEFINE_PARAMETERS(
		(ParamInt<px4::params::ODRV_BAL_SAT>) _param_bal_sat,
		(ParamInt<px4::params::ODRV_BAL_RUN>) _param_bal_run,
		(ParamFloat<px4::params::ODRV_BAL_TILT>) _param_tilt,
		(ParamFloat<px4::params::ODRV_BAL_RATE>) _param_rate_limit,
		(ParamFloat<px4::params::ODRV_BAL_KP>) _param_kp,
		(ParamFloat<px4::params::ODRV_BAL_KD>) _param_kd,
		(ParamFloat<px4::params::ODRV_BAL_KV>) _param_kv,
		(ParamFloat<px4::params::ODRV_BAL_KY>) _param_ky,
		(ParamFloat<px4::params::ODRV_BAL_KYFF>) _param_kyff,
		(ParamFloat<px4::params::ODRV_BAL_KFF>) _param_kff,
		(ParamFloat<px4::params::ODRV_BAL_KI>) _param_ki,
		(ParamFloat<px4::params::ODRV_BAL_TRIM>) _param_trim,
		(ParamFloat<px4::params::ODRV_BAL_DZ>) _param_deadzone,
		(ParamFloat<px4::params::ODRV_BAL_VMAX>) _param_speed_limit,
		(ParamInt<px4::params::ODRV_BAL_DIR_R>) _param_right_sign,
		(ParamInt<px4::params::ODRV_BAL_DIR_L>) _param_left_sign,
		(ParamFloat<px4::params::ODRV_MAX_TRQ>) _param_max_torque,
		(ParamFloat<px4::params::ODRV_SLEW_TRQ>) _param_torque_slew
	)
};
}
