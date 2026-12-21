#pragma once
#include <cstdint>
#ifdef RON_BALANCE
#include "BalanceCg.hpp"
#include <uORB/topics/ron_balance_status.h>
#include <uORB/topics/ron_balance_cg.h>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/ron_balance_setpoint.h>
#endif

// ABI shared with balance.rs, all fields are 32-bit scalars.
struct BalanceInput {
	float lean, roll, rate, yaw_rate;
	float right, left, speed_sp, yaw_sp;
	float kp, kd, kv, ky;
	float trim, limit, slew, speed_limit;
	int32_t right_sign, left_sign;
	float prev_right, prev_left, dt;
	uint32_t active;
	float tilt, rate_limit, roll_rate, cg;
};
struct BalanceOutput { float right, left; };
static_assert(sizeof(BalanceInput) == 104 && sizeof(BalanceOutput) == 8, "balance ABI");
extern "C" int32_t ron_balance_step(const BalanceInput *, BalanceOutput *);
