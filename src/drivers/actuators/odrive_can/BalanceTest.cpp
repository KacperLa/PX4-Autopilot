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
	enum { ARMING_STATE_ARMED = 2, ARMING_STATE_DISARMED = 1, NAVIGATION_STATE_MANUAL = 0, NAVIGATION_STATE_AUTO_LOITER = 4 };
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
	float cg_velocity{}, reaction{}, payload_kg{}, confidence{1.f};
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

TEST(RobotGuard, CommonSaturationNotSteering)
{
	BalanceInput in{};
	BalanceGuard g{};
	BalanceTerms t{};
	in.kp = 12.f;
	in.limit = 1.f;
	in.lean = .1f;
	for (unsigned n = 1; n < 25; ++n) {
		EXPECT_EQ(ron_guard(&in, &g, &t, 4000, 100, 100), 1u);
	}
	EXPECT_EQ(ron_guard(&in, &g, &t, 4000, 100, 100), 5u);
	in.lean = 0.f;
	in.ky = 2.f;
	in.yaw_sp = 1.f;
	EXPECT_EQ(ron_guard(&in, &g, &t, 4000, 100, 100), 0u);
	EXPECT_EQ(g.saturation_us, 0u);
	EXPECT_FLOAT_EQ(t.turn, 2.f);
}

TEST(RobotGuard, DivergenceAndOscillation)
{
	BalanceInput in{};
	BalanceGuard g{};
	BalanceTerms t{};
	in.right_sign = 1;
	in.left_sign = -1;
	in.limit = 2.f;
	in.speed_limit = 4.f;
	in.rate = .5f;
	for (int n = 0; n < 25; ++n) {
		in.lean = .05f + n * .002f;
		in.right = 2.f + n * .03f;
		in.left = -in.right;
		EXPECT_EQ(ron_guard(&in, &g, &t, 4000, 500, 100), n == 24 ? 8u : 0u);
	}
	in.rate = 0.f;
	for (int n = 0; n < 100; ++n) {
		EXPECT_EQ(ron_guard(&in, &g, &t, 4000, 500, 100), 0u);
	}
	for (int n = 0; n < 5; ++n) {
		in.lean = -in.lean;
		ron_guard(&in, &g, &t, 4000, 500, 100);
	}
	EXPECT_EQ(ron_guard(&in, &g, &t, 4000, 500, 100), 2u);
}

TEST(ArmCompensation, ExtendedBoundsConfidenceAndTimeout)
{
	ron::Compensation cg{};
	Sample s{now, now-1, 0.f, .5f};
	s.cg_velocity = .2f;
	s.payload_kg = 1.f;
	s.reaction = .1f;
	cg.remember(s.echo);
	cg.update(now, 0, 4000, 2, .05f, .1f, 200, &s);
	EXPECT_FALSE(cg.current);
	ASSERT_TRUE(cg.limits(.05f, .1f));
	s.confidence = .5f;
	cg.update(now, 0, 4000, 2, .05f, .1f, 200, &s);
	EXPECT_FALSE(cg.current);
	s.confidence = 1.f;
	cg.update(now, 0, 4000, 2, .05f, .1f, 200, &s);
	EXPECT_TRUE(cg.current);
	EXPECT_LT(cg.target, 0.f);
	EXPECT_FLOAT_EQ(cg.reaction, .1f);
	cg.update(now+201000, 0, 4000, 2, .05f, .1f, 200, &s);
	EXPECT_FALSE(cg.current);
	EXPECT_EQ(cg.reaction, 0.f);
}

TEST(BalanceGate, ShadowAndAuthorityAreExclusive)
{
	for (int enable : {-1, 0, 1, 2}) {
		for (int shadow : {-1, 0, 1, 2}) {
			const auto a = ron::authority(enable, shadow);
			EXPECT_EQ(a == ron::Authority::Balance, enable == 1 && shadow == 0);
			EXPECT_EQ(a == ron::Authority::Shadow, enable == 0 && shadow == 1);
		}
	}
}

TEST(ArmCompensation, ExtendedWireCompatibility)
{
	uint8_t p[44] = {'R','C','G','2',1};
	const float fields[] = {.1f,.5f,.2f,-.01f,1.2f,.95f,.3f,-.25f};
	memcpy(p+12, fields, sizeof(fields));
	Sample s{};
	EXPECT_FALSE(ron::decode(p, 43, s));
	EXPECT_FALSE(ron::decode(p, 44, s));
	p[3]='3';
	EXPECT_FALSE(ron::decode(p, 44, s));
	ASSERT_TRUE(ron::decode(p, 36, s));
	EXPECT_FLOAT_EQ(s.cg_velocity,.2f);
	EXPECT_FLOAT_EQ(s.reaction,-.01f);
	EXPECT_FLOAT_EQ(s.payload_kg,1.2f);
	EXPECT_FLOAT_EQ(s.confidence,.95f);
	p[3]='1';
	ASSERT_TRUE(ron::decode(p,20,s));
	EXPECT_FLOAT_EQ(s.reaction,0.f);
	EXPECT_FLOAT_EQ(s.confidence,1.f);
}

#include "WheelJournal.hpp"

TEST(WheelJournal, MarksOnlyAcceptedWritesAndRetainsFailedAttempt)
{
	using namespace odrive_can;
	ron::WheelJournal j;
	EXPECT_TRUE(std::isnan(j.queued[0]));
	j.record(0, set_input_torque(0, -0.02f), true);
	j.record(1, set_input_torque(1, 0.02f), false);
	EXPECT_EQ(j.mode, 1);
	EXPECT_EQ(j.written, 1);
	EXPECT_EQ(j.failed, 2);
	EXPECT_FLOAT_EQ(j.queued[0], -0.02f);
	EXPECT_TRUE(std::isnan(j.queued[1]));
	j.record(0, set_input_torque(0, 0.f), false);
	j.record(1, set_input_torque(1, 0.f), true);
	j.record(1, set_axis_state(1, AxisState::Idle), true);
	EXPECT_EQ(j.idle, 2);
	EXPECT_EQ(j.failed, 3);
	EXPECT_EQ(j.written, 3);
	EXPECT_FLOAT_EQ(j.queued[0], -0.02f);
	EXPECT_FLOAT_EQ(j.queued[1], 0.f);
	j = {};
	j.record(1, set_input_velocity(1, -0.1f), true);
	EXPECT_EQ(j.mode, 2);
	EXPECT_EQ(j.written, 2);
	EXPECT_TRUE(std::isnan(j.queued[0]));
	EXPECT_FLOAT_EQ(j.queued[1], -0.1f);
}

TEST(WheelBench, RejectsCommanderInhibits)
{
	struct TestStatus : Status { bool safety_button_available{true}, safety_off{true}; } s;
	Armed a;
	a.armed = false;
	s.arming_state = Status::ARMING_STATE_DISARMED;
	ASSERT_TRUE(ron::test_allowed(a,s));
	for (auto flag : {&Armed::armed,&Armed::kill,&Armed::termination,&Armed::lockdown,&Armed::in_esc_calibration_mode}) {
		a.*flag = true;
		EXPECT_FALSE(ron::test_allowed(a,s));
		a.*flag = false;
	}
	s.safety_off = false;
	EXPECT_FALSE(ron::test_allowed(a,s));
	s.safety_off = true;
	s.failsafe = true;
	EXPECT_FALSE(ron::test_allowed(a,s));
	s.failsafe = false;
	s.arming_state = Status::ARMING_STATE_ARMED;
	EXPECT_FALSE(ron::test_allowed(a,s));
}

TEST(BalanceGate, EncoderControlDeadline)
{
	EXPECT_TRUE(ron::encoder_fresh(now, now - 30000));
	EXPECT_FALSE(ron::encoder_fresh(now, now - 30001));
	EXPECT_FALSE(ron::encoder_fresh(now, now + 1));
	EXPECT_FALSE(ron::feedback_valid(now, now, now, now, now - 30001, 4000));
}

#include "Session.hpp"

TEST(Session, NoImplicitHardwareOrParameterEscalation)
{
	using ron::Session;
	char start[] = "start", sim[] = "sim", shadow[] = "shadow", hardware[] = "hardware";
	char confirm[] = "confirm", typo[] = "confirmed", bench[] = "bench-left";
	char *args[] = {start, hardware, confirm};
	EXPECT_EQ(ron::select_session(1, args), Session::Off);
	EXPECT_EQ(ron::select_session(2, args), Session::Off);
	EXPECT_EQ(ron::select_session(3, args), Session::Hardware);
	args[2] = typo;
	EXPECT_EQ(ron::select_session(3, args), Session::Off);
	args[1] = bench;
	EXPECT_EQ(ron::select_session(2, args), Session::Off);
	args[2] = confirm;
	EXPECT_EQ(ron::select_session(3, args), Session::Off);
	args[1] = shadow;
	EXPECT_EQ(ron::select_session(2, args), Session::Shadow);
	EXPECT_EQ(ron::select_session(3, args), Session::Off);
	args[1] = sim;
	EXPECT_EQ(ron::select_session(2, args), Session::Sim);
	for (int enabled = -1; enabled <= 2; ++enabled) {
		for (int preview = -1; preview <= 2; ++preview) {
			EXPECT_FALSE(ron::can_write(Session::Sim));
			EXPECT_FALSE(ron::can_write(Session::Shadow));
			EXPECT_FALSE(ron::can_write(Session::Off));
			EXPECT_EQ(ron::compatible(Session::Hardware, enabled, preview), (enabled == 0 || enabled == 1) && preview == 0);
			EXPECT_EQ(ron::compatible(Session::Shadow, enabled, preview), enabled == 0 && preview == 1);
		}
	}
}

TEST(Session, QuietTelemetryExpiresAndCannotCrossSessions)
{
	ron::QuietWindow q;
	EXPECT_FALSE(q.active(0, 0, 0));
	EXPECT_FALSE(q.active(2, 1, 1));
	EXPECT_TRUE(q.active(2, 2, 2));
	EXPECT_TRUE(q.active(2, 0, 100001));
	EXPECT_FALSE(q.active(2, 0, 100002));
	EXPECT_TRUE(q.active(2, 2, 100003));
	EXPECT_FALSE(q.active(3, 0, 100004));
	EXPECT_FALSE(q.active(3, 2, 100005));
	EXPECT_TRUE(q.active(3, 3, 100006));
	EXPECT_FALSE(q.active(0, 0, 100007));
}

TEST(Session, FastPollIsExplicitAndRestores)
{
	using ron::Session;
	char start[] = "start", sim[] = "sim", option[] = "fast-dma", hardware[] = "hardware";
	char *args[] = {start, sim, option};
	EXPECT_FALSE(ron::fast_sim_requested(2, args));
	EXPECT_TRUE(ron::fast_sim_requested(3, args));
	EXPECT_EQ(ron::select_session(3, args), Session::Sim);
	EXPECT_EQ(ron::select_session(4, args), Session::Off);
	args[1] = hardware;
	EXPECT_EQ(ron::select_session(3, args), Session::Off);
	static int changes;
	changes = 0;
	auto apply = [](bool fast) { changes = changes * 10 + (fast ? 1 : 2); };
	ron::SimulationPoll poll{};
	for (auto s : {Session::Off, Session::Shadow, Session::Hardware}) {
		poll.update(true, s, false, apply);
	}
	poll.update(false, Session::Sim, false, apply);
	EXPECT_EQ(changes, 0);
	poll.update(true, Session::Sim, false, apply);
	poll.update(true, Session::Sim, false, apply);
	EXPECT_EQ(changes, 1);
	poll.update(true, Session::Sim, true, apply);
	EXPECT_EQ(changes, 12);
	poll.update(true, Session::Sim, false, apply);
	poll.update(false, Session::Sim, true, apply);
	EXPECT_EQ(changes, 1212);
}

TEST(Session, RequiresCurrentConsistentDisarm)
{
	Armed a;
	Status s;
	EXPECT_FALSE(ron::disarmed(now, a, s));
	s.arming_state = Status::ARMING_STATE_DISARMED;
	EXPECT_FALSE(ron::disarmed(now, a, s));
	a.armed = false;
	EXPECT_TRUE(ron::disarmed(now, a, s));
	EXPECT_FALSE(ron::disarmed(now + 750001, a, s));
	for (auto flag : {&Armed::kill, &Armed::lockdown, &Armed::termination, &Armed::in_esc_calibration_mode}) {
		a.*flag = true;
		EXPECT_FALSE(ron::disarmed(now, a, s));
		a.*flag = false;
	}
	s.failsafe = true;
	EXPECT_FALSE(ron::disarmed(now, a, s));
}

TEST(Session, RequiresExplicitSimulationResetAfterLossOrRestart)
{
	ron::SimulationEpoch e;
	EXPECT_FALSE(e.accept(0, now, true));
	EXPECT_FALSE(e.accept(1, now, false));
	EXPECT_TRUE(e.accept(1, now, true));
	EXPECT_TRUE(e.accept(1, now + 4000, false));
	EXPECT_FALSE(e.accept(1, now + 105000, false));
	EXPECT_FALSE(e.accept(1, now + 109000, false));
	EXPECT_TRUE(e.accept(1, now + 113000, true));
	EXPECT_FALSE(e.accept(2, now + 117000, false));
	EXPECT_TRUE(e.accept(2, now + 121000, true));
	EXPECT_FALSE(e.accept(0, now + 125000, false));
	EXPECT_FALSE(e.accept(2, now + 129000, false));
}

TEST(BalanceWire, UnwrappedWheelTelemetry)
{
	struct {
		uint64_t timestamp;
		float wheel_angle[4], wheel_speed[4];
	} sample{123456789, {10.f, -20.f}, {1.f, -2.f}};
	uint8_t bytes[ron::WheelsLength]{};
	ron::encode_wheels(sample, bytes);
	EXPECT_EQ(memcmp(bytes, "RWH1", 4), 0);
	EXPECT_EQ(odrive_can::get_le<uint64_t>(bytes + 4), sample.timestamp);
	EXPECT_FLOAT_EQ(odrive_can::get_le<float>(bytes + 12), 10.f);
	EXPECT_FLOAT_EQ(odrive_can::get_le<float>(bytes + 16), -20.f);
	EXPECT_FLOAT_EQ(odrive_can::get_le<float>(bytes + 20), 1.f);
	EXPECT_FLOAT_EQ(odrive_can::get_le<float>(bytes + 24), -2.f);
}

#include "ControlSample.hpp"
TEST(ManualSteering, OnlyFreshSelectedInputAfterCenter)
{
	struct {
		bool valid{true};
		uint64_t timestamp_sample{now};
		float pitch{1.f}, yaw{};
		uint8_t data_source{2}, source_component_id{191};
		uint32_t source_system_id{1};
	} m;
	ron::ManualSteering sticks{};
	BalanceInput in{};
	in.speed_limit = 1.f;
	auto apply = [&](uint64_t t, float v, float yaw) {
		sticks.apply(in, m, t, now - 1);
		EXPECT_FLOAT_EQ(in.speed_sp, v);
		EXPECT_FLOAT_EQ(in.yaw_sp, yaw);
	};
	apply(now, 0, 0);
	m.pitch = 0;
	apply(now, 0, 0);
	m.timestamp_sample += 40000;
	m.pitch = .5f;
	m.yaw = -.5f;
	apply(m.timestamp_sample, .25f, -1.f);
	m.pitch = -1.f;
	m.yaw = 1.f;
	apply(++m.timestamp_sample, -.5f, 2.f);
	m.source_component_id++;
	apply(m.timestamp_sample, 0, 0);
	m.pitch = m.yaw = 0;
	apply(++m.timestamp_sample, 0, 0);
	m.pitch = 1.f;
	apply(m.timestamp_sample + 100001, 0, 0);
	m.timestamp_sample += 110000;
	apply(m.timestamp_sample, 0, 0);
	m.pitch = 0;
	apply(++m.timestamp_sample, 0, 0);
	m.pitch = NAN;
	m.yaw = 1;
	apply(++m.timestamp_sample, 0, 0);
	m.pitch = .5f;
	m.valid = false;
	apply(++m.timestamp_sample, 0, 0);
}

#include "DriveTrim.hpp"

TEST(DriveTrim, FeedforwardIntegralAntiWindupAndBleed)
{
	ron::DriveTrim trim{};
	// Zero gains stay strictly zero.
	EXPECT_FLOAT_EQ(trim.update(true, 0.004f, 1.0f, 0.0f, 0.09f, 0.09f, 0.35f, false, 0.f, 0.f), 0.f);

	// Immediate feedforward plus integral growth when speed lags setpoint.
	const float d1 = trim.update(true, 0.004f, 1.0f, 0.0f, 0.09f, 0.09f, 0.35f, false, 0.04f, 0.10f);
	EXPECT_NEAR(d1, 0.04f + 0.0004f, 1e-5f);

	// Dynamic tilt headroom clamp keeps trim + drive_lean <= tilt - 0.05.
	float d = d1;
	for (int k = 0; k < 2000; ++k) {
		d = trim.update(true, 0.004f, 2.0f, 0.0f, 0.15f, 0.09f, 0.35f, false, 0.05f, 0.20f);
	}
	EXPECT_LE(d, 0.18f + 1e-5f);
	EXPECT_LE(0.09f + d, 0.35f - 0.05f + 1e-5f);

	// Outward saturation blocks further positive integration, while reverse unwinds.
	const float before_sat = trim.integral();
	trim.update(true, 0.004f, 2.0f, 0.0f, 0.15f, 0.09f, 0.35f, true, 0.05f, 0.20f);
	EXPECT_FLOAT_EQ(trim.integral(), before_sat);
	trim.update(true, 0.004f, -1.0f, 0.5f, 0.15f, 0.09f, 0.35f, true, 0.05f, 0.20f);
	EXPECT_LT(trim.integral(), before_sat);

	// Stick release drops feedforward immediately and rapidly bleeds integral to zero.
	const float released = trim.update(true, 0.004f, 0.0f, 0.0f, 0.09f, 0.09f, 0.35f, false, 0.05f, 0.20f);
	EXPECT_LT(released, before_sat);
	for (int k = 0; k < 500; ++k) {
		trim.update(true, 0.004f, 0.0f, 0.0f, 0.09f, 0.09f, 0.35f, false, 0.05f, 0.20f);
	}
	EXPECT_FLOAT_EQ(trim.drive_lean(), 0.f);
	EXPECT_FLOAT_EQ(trim.integral(), 0.f);

	// Inactive resets immediately.
	trim.update(true, 0.004f, 1.0f, 0.0f, 0.09f, 0.09f, 0.35f, false, 0.04f, 0.10f);
	EXPECT_GT(trim.drive_lean(), 0.f);
	EXPECT_FLOAT_EQ(trim.update(false, 0.004f, 1.0f, 0.0f, 0.09f, 0.09f, 0.35f, false, 0.04f, 0.10f), 0.f);
	EXPECT_FLOAT_EQ(trim.integral(), 0.f);
}
