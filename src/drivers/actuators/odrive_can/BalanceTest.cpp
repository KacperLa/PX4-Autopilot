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

#include "DriveDiagnostics.hpp"

TEST(DriveDiagnostics, TransientAndLatchedHistory)
{
	ron::DriveDetail d{};
	odrive_can::Heartbeat h{};
	h.controller_flags = 128;
	d.heartbeat(10, h);
	EXPECT_FALSE(d.trip);
	h.axis_error = 256;
	h.encoder_flags = 1;
	d.heartbeat(20, h);
	d.heartbeat(21, h);
	EXPECT_EQ(d.count, 1u);
	EXPECT_EQ(d.last_time, 20u);
	EXPECT_EQ(d.last_flags, 2);
	odrive_can::Frame f{odrive_can::make_id(1, odrive_can::Command::GetEncoderError), 8, {4}};
	EXPECT_TRUE(d.receive(22, f));
	d.heartbeat(23, {});
	EXPECT_TRUE(d.trip);
	EXPECT_EQ(d.last_axis, 256u);
	EXPECT_EQ(d.last[1], 4u);
	d.heartbeat(24, h);
	EXPECT_EQ(d.count, 2u);
	EXPECT_EQ(d.last[1], 0u);
}

TEST(DriveDiagnostics, FullMotorWidthAndAges)
{
	ron::DriveDetail d{};
	odrive_can::Frame f{odrive_can::make_id(4, odrive_can::Command::GetMotorError), 8, {8,0,0,0,8}};
	EXPECT_TRUE(d.receive(100, f));
	EXPECT_EQ(d.value[0], 0x800000008ULL);
	f.length = 4;
	EXPECT_FALSE(d.receive(110, f));
	f.length = 8;
	f.remote_request = true;
	EXPECT_FALSE(d.receive(120, f));
	EXPECT_EQ(d.stamp[0], 100u);
	EXPECT_EQ(ron::age_ms(10100, 100), 10);
	EXPECT_EQ(ron::age_ms(100, 0), UINT16_MAX);
	EXPECT_EQ(ron::age_ms(100, 101), UINT16_MAX);
}

struct ClearTestRequest {
	uint64_t timestamp{105}, echo{100};
	uint8_t right{2}, left{3};
};

TEST(DriveDiagnostics, ClearInterlocks)
{
	ClearTestRequest r;
	EXPECT_FALSE(ron::ClearGuard{}.accept(r, 110, 100, false, 2, 3));
	EXPECT_FALSE(ron::ClearGuard{}.accept(r, 110, 100, true, 3, 2));
	EXPECT_FALSE(ron::ClearGuard{}.accept(r, 110, 99, true, 2, 3));
	EXPECT_FALSE(ron::ClearGuard{}.accept(r, 400101, 100, true, 2, 3));
	ron::ClearGuard g;
	ASSERT_TRUE(g.accept(r, 110, 100, true, 2, 3));
	g.confirm(120, true, true, 110, 115);
	EXPECT_EQ(g.result, 1);
	g.confirm(130, true, false, 120, 125);
	EXPECT_EQ(g.result, 1);
	g.confirm(140, true, true, 130, 135);
	EXPECT_EQ(g.result, 2);
	EXPECT_FALSE(g.accept(r, 150, 100, true, 2, 3));
	EXPECT_EQ(g.result, 2);
}

TEST(DriveDiagnostics, ClearTimeoutAndEncoding)
{
	uint8_t p[14] = {'R','C','L','1',100,0,0,0,0,0,0,0,2,3};
	ClearTestRequest r;
	EXPECT_FALSE(ron::decode_clear(p, 13, r));
	ASSERT_TRUE(ron::decode_clear(p, 14, r));
	ron::ClearGuard g;
	ASSERT_TRUE(g.accept(r, 110, 100, true, 2, 3));
	g.confirm(1600000, true, true, 200, 200);
	EXPECT_EQ(g.result, 5);
	p[12] = 3;
	EXPECT_FALSE(ron::decode_clear(p, 14, r));
}
