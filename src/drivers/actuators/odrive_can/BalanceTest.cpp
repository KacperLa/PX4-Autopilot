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
	in.tilt = 0.30f;
	in.rate_limit = 4.f;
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

#include "BalanceCg.hpp"
#include "BalanceWire.hpp"

namespace {
struct Sample {
	uint64_t timestamp;
	uint64_t echo;
	float forward;
	float height;
};

TEST(ArmCompensation, RejectsWrongRouteAndMalformedPackets)
{
	EXPECT_TRUE(ron::addressed(true, 1, 1, 1, 191, 1, 1));
	EXPECT_FALSE(ron::addressed(false, 1, 1, 1, 191, 1, 1));
	EXPECT_FALSE(ron::addressed(true, 1, 1, 2, 191, 1, 1));
	EXPECT_FALSE(ron::addressed(true, 1, 1, 1, 190, 1, 1));
	EXPECT_FALSE(ron::addressed(true, 1, 1, 1, 191, 0, 1));
	EXPECT_FALSE(ron::addressed(true, 1, 1, 1, 191, 1, 0));
	Sample s{};
	uint8_t bytes[20] = {'R','C','G','1', 42,0,0,0,0,0,0,0,0,0,0x80,0x3d,0,0,0,0x3f};
	EXPECT_FALSE(ron::decode(bytes, 19, s));
	ASSERT_TRUE(ron::decode(bytes, 20, s));
	EXPECT_EQ(s.echo, 42u);
	EXPECT_EQ(s.forward, 0.0625f);
	EXPECT_EQ(s.height, 0.5f);
	bytes[3] = '2';
	EXPECT_FALSE(ron::decode(bytes, 20, s));
}

TEST(ArmCompensation, DisabledPreviewAndExpiry)
{
	ron::Compensation cg;
	Sample s{now, now-10000, 0.05f, 0.5f};
	cg.remember(s.echo);
	cg.update(now, 0, 4000, 0, 0.04f, 0.1f, 250, &s);
	EXPECT_FLOAT_EQ(cg.target, 0.f);
	cg.update(now, 0, 4000, 1, 0.04f, 0.1f, 250, &s);
	EXPECT_FLOAT_EQ(cg.applied, 0.f);
	EXPECT_FLOAT_EQ(cg.target, -0.04f);
	cg.reset();
	cg.update(now, 0, 4000, 2, 0.04f, 0.1f, 250, &s);
	EXPECT_FLOAT_EQ(cg.applied, -0.0004f);
	for (int i=1; i<=50; ++i) {
		cg.update(now + i * 4000, 0, 4000, 2, 0.04f, 0.1f, 250, &s);
	}
	EXPECT_EQ(cg.rejected, 50u);
	EXPECT_NEAR(cg.applied, -0.0204f, 0.00001f);
	cg.update(now + 250001, 0, 4000, 2, 0.04f, 0.1f, 250, &s);
	EXPECT_FALSE(cg.current);
	EXPECT_FLOAT_EQ(cg.target, 0.f);
	EXPECT_NEAR(cg.applied, -0.02f, 0.00001f);
	for (int i=0; i<60; ++i) {
		cg.update(now + 260000 + i * 4000, 0, 4000, 2, 0.04f, 0.1f, 250, &s);
	}
	EXPECT_FLOAT_EQ(cg.applied, 0.f);
}

TEST(ArmCompensation, InvalidSamplesAndPreArm)
{
	ron::Compensation cg;
	cg.remember(now);
	cg.remember(now-500000);
	for (auto s : {Sample{now,now,NAN,0.4f}, Sample{now,now,0.05f,INFINITY},
		       Sample{now,now,0.1f,0.f}, Sample{now,now+1,0.01f,0.5f},
		       Sample{now,now-1,0.01f,0.5f}, Sample{now,now-500000,0.01f,0.5f}}) {
		cg.update(now,0,4000,2,0.1f,0.2f,250,&s);
		EXPECT_FALSE(cg.current);
	}
	Sample good{now,now,-0.01f,0.5f};
	cg.update(now,now,4000,2,0.1f,0.2f,250,&good);
	EXPECT_FALSE(cg.current);
	cg.update(now,now-1,4000,2,0.1f,0.2f,250,&good);
	EXPECT_TRUE(cg.current);
	EXPECT_GT(cg.applied,0.f);
	EXPECT_FALSE(ron::Compensation::configured(2,0.2f,0.2f,250));
}

TEST(BalanceGate, ContinuousDwell)
{
	ron::Dwell dwell;
	EXPECT_FALSE(dwell.update(now,true,500));
	EXPECT_FALSE(dwell.update(now+499999,true,500));
	EXPECT_FALSE(dwell.update(now+500000,false,500));
	EXPECT_FALSE(dwell.update(now+510000,true,500));
	EXPECT_TRUE(dwell.update(now+1010000,true,500));
	EXPECT_FALSE(dwell.update(now+1020000,false,500));
}
} // namespace
