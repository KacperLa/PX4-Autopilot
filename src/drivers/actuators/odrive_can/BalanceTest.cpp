#include "BalanceGate.hpp"
#include "Balance.hpp"
#include "CANSimple.hpp"
#include <gtest/gtest.h>

namespace
{
constexpr uint64_t now = 1000000;
struct Armed {
	uint64_t timestamp{now};
	bool armed{true}, kill{}, termination{}, lockdown{}, in_esc_calibration_mode{};
};
struct Status {
	enum { ARMING_STATE_ARMED = 2, ARMING_STATE_DISARMED = 1, NAVIGATION_STATE_MANUAL = 0 };
	uint64_t timestamp{now};
	int arming_state{ARMING_STATE_ARMED};
	int nav_state{NAVIGATION_STATE_MANUAL};
	bool failsafe{};
};
using ron::Gate;
TEST(BalanceGate, RequiresObservedDisarmAndFreshCommander)
{
	Armed a;
	Status s;
	EXPECT_EQ(ron::gate(now, a, s, false, true, false), Gate::Fault);
	EXPECT_EQ(ron::gate(now, a, s, true, true, false), Gate::Run);
	EXPECT_EQ(ron::gate(now, a, s, true, false, true), Gate::Fault);
	a.armed = false;
	EXPECT_EQ(ron::gate(now, a, s, true, false, false), Gate::Fault);
	EXPECT_EQ(ron::gate(now, a, s, true, true, false), Gate::Wait);
	s.arming_state = Status::ARMING_STATE_DISARMED;
	EXPECT_EQ(ron::gate(now, a, s, false, false, true), Gate::Disarmed);
	s.timestamp = 1;
	EXPECT_EQ(ron::gate(now, a, s, true, false, true), Gate::Fault);
}

TEST(BalanceGate, Interlocks)
{
	for (auto flag : {&Armed::kill, &Armed::termination, &Armed::lockdown, &Armed::in_esc_calibration_mode}) {
		Armed a;
		a.*flag = true;
		EXPECT_EQ(ron::gate(now, a, Status{}, true, false, false), Gate::Fault);
	}

	Status s;
	s.failsafe = true;
	EXPECT_EQ(ron::gate(now, Armed{}, s, true, false, false), Gate::Fault);
	s.failsafe = false;
	s.nav_state = 3;
	EXPECT_EQ(ron::gate(now, Armed{}, s, true, false, false), Gate::Fault);
}

TEST(BalanceGate, StaleFutureAndOverrun)
{
	EXPECT_TRUE(ron::feedback_valid(now, now, now, now, now, 4000));
	EXPECT_FALSE(ron::feedback_valid(now, now, now, now, now, 12001));
	EXPECT_FALSE(ron::feedback_valid(now, now, now - 16001, now, now, 4000));
	EXPECT_FALSE(ron::feedback_valid(now, now - 30001, now, now, now, 4000));
	EXPECT_FALSE(ron::feedback_valid(now, now, now, now + 1, now, 4000));
	EXPECT_FALSE(ron::feedback_valid(now, now, now, now, 0, 4000));
}

TEST(BalanceIntegration, RustToCAN)
{
	BalanceInput in{};
	in.active = 1;
	in.lean = 0.05f;
	in.kp = 10.f;
	in.kd = 1.f;
	in.kv = 1.f;
	in.right_sign = 1;
	in.left_sign = -1;
	in.limit = 2.f;
	in.slew = 200.f;
	in.dt = 0.004f;
	in.speed_limit = 3.f;
	BalanceOutput out{};
	ASSERT_EQ(ron_balance_step(&in, &out), 1);
	const auto r = odrive_can::set_input_torque(0, out.right);
	const auto l = odrive_can::set_input_torque(1, out.left);
	EXPECT_EQ(r.id, 0x0e);
	EXPECT_EQ(l.id, 0x2e);
	EXPECT_FLOAT_EQ(odrive_can::get_le<float>(r.data), 0.5f);
	EXPECT_FLOAT_EQ(odrive_can::get_le<float>(l.data), -0.5f);
	in.lean = 1.f;
	EXPECT_EQ(ron_balance_step(&in, &out), 0);
	EXPECT_FLOAT_EQ(out.right, 0.f);
	EXPECT_FLOAT_EQ(out.left, 0.f);
}
} // namespace
