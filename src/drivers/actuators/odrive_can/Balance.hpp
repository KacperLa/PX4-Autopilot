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
#include <uORB/topics/manual_control_setpoint.h>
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
	float tilt, rate_limit, roll_rate, cg, reaction, deadzone;
	float ky_ff, drive_lean;
};
struct BalanceOutput { float right, left; };
static_assert(sizeof(BalanceInput) == 120 && sizeof(BalanceOutput) == 8, "balance ABI");
extern "C" int32_t ron_balance_step(const BalanceInput *, BalanceOutput *);

struct BalanceEffort { float common, turn; };
extern "C" int32_t ron_demand(const BalanceInput *, BalanceEffort *);
extern "C" int32_t ron_allocate(const BalanceInput *, const BalanceEffort *, BalanceOutput *);

struct BalanceTerms { float p, d, v, turn; };
struct BalanceGuard {
	uint32_t saturation_us, divergence_us, crossing_us, crossings;
	int32_t side;
	float start_speed, start_lean;
};
static_assert(sizeof(BalanceGuard) == 28 && sizeof(BalanceTerms) == 16, "guard ABI");
extern "C" uint32_t ron_guard(const BalanceInput *, BalanceGuard *, BalanceTerms *, uint32_t, uint32_t, uint32_t);
