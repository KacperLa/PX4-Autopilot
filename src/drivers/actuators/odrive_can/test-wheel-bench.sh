#!/usr/bin/env bash
# Compile the actual work-item bench method against fake uORB, time and CAN.
set -euo pipefail
cd "$(dirname "$0")"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cat >"$work/bench.cpp" <<'CPP'
#define PX4_ERR(...) ((void)0)
#define PX4_INFO(...) ((void)0)
#include "Session.hpp"
#include "DriveLink.hpp"
#include "WheelVelocity.hpp"
#include "BalanceCg.hpp"
#include "WheelJournal.hpp"
#include <algorithm>
#include <cassert>
#include <cfloat>
#include <vector>
using namespace odrive_can;
using hrt_abstime = uint64_t;
static hrt_abstime clock_us;
static hrt_abstime hrt_absolute_time() { return clock_us; }
namespace math {
using std::min;
template<class T> T constrain(T v, T lo, T hi) {return std::clamp(v,lo,hi);}
}
struct actuator_test_s {
	enum { ACTION_DO_CONTROL=1, FUNCTION_MOTOR1=101 };
	uint64_t timestamp;
	uint16_t function;
	float value;
	unsigned action,timeout_ms;
};
struct Queue {
	unsigned gen{}, skip{};
	std::vector<actuator_test_s> data;
	bool updated() const {return !data.empty();}
	unsigned get_last_generation() const {return gen;}
	bool update(actuator_test_s *out) {
		if (data.empty()) return false;
		*out=data.front(); data.erase(data.begin());
		gen+=1+skip;
		return true;
	}
};
enum class OutputFunction { Motor1=101, Motor2=102, MotorMax=112, Servo1=201, ServoMax=215 };
struct actuator_motors_s { unsigned reversible_flags; };
struct actuator_servos_trim_s { enum { NUM_CONTROLS=15 }; float trim[15]; };
struct FunctionMotors { static void updateValues(unsigned,float,float *v,int) { *v=*v*2-1; } };
namespace uORB { struct Subscription: Queue { template<class T> bool copy(T *) {return false;} }; }
#define ORB_ID(topic)
#define PWM_OUTPUT_MAX_CHANNELS 16
static uint64_t hrt_elapsed_time(const uint64_t *t) {return clock_us-*t;}
namespace time_literals { constexpr uint64_t operator""_ms(unsigned long long n) {return n*1000;} }
CPP
native=../../../lib/mixer_module/actuator_test
sed -n '/^class ActuatorTest/,$p' "$native.hpp" | sed 's/^private:/public:/' >>"$work/bench.cpp"
sed -n '/^using namespace time_literals/,$p' "$native.cpp" >>"$work/bench.cpp"
cat >>"$work/bench.cpp" <<'CPP'
#undef ORB_ID
template<class T> struct Param { T v; T get() const {return v;} };
#ifdef TEST_DRIVE_BOUNDARY
#include "DriveBoundaryTest.hpp"
#endif
struct ODriveCAN {
#ifdef TEST_DRIVE_BOUNDARY
	TestTopic<ron_drive_feedback_s> _feedback_pub;
	ron::WheelVelocity _velocity_log[2]{};
	TestTopic<ron_drive_command_s> _command_sub;
	TestTopic<actuator_armed_s> _armed_sub;
	TestTopic<vehicle_status_s> _status_sub;
	uint64_t _session_id{}, _first_feedback{}, _last_command{}, _peak_interval{}, _balance_tick{};
	bool _saw_disarm{};
	void restart_disarmed(uint64_t);
	bool reload_gain(uint64_t){return false;}
	bool _operator_stop{};
	void finish_operator_stop();
	void service_motion();
	struct { uint64_t sent{}; int result{}; } _clear;
	bool watchdog_pair(uint64_t) const {return false;}
	void publish_snapshot(uint64_t);
	void log_outputs(uint64_t, ron_balance_trace_s &) {}
	unsigned diagnostic_calls{};
	void diagnostics(uint64_t, bool) { ++diagnostic_calls; }
	void report_feedback(uint64_t) {}
#endif
	enum class DriverState {Disarmed, WaitingForClosedLoop, Active, FaultLatched};
	DriverState _state{DriverState::Disarmed};
	ron::Session _session{ron::Session::Hardware};
	ron::Bench _bench{};
	static constexpr unsigned AxisCount = 2;
	bool _revoked{};
	ron::DriveLink _link[2]{};
	void service_links(uint64_t);
	void stop_once();
	static constexpr OutputFunction WheelFunctions[2]{OutputFunction::Motor1,OutputFunction::Motor2};
	ActuatorTest _wheel_test{WheelFunctions};
	ActuatorTest::SingleMotor _single{};
	Queue _parameter_update_sub;
	bool configuration_changed() { return _parameter_update_sub.updated(); }
	struct Axis {
		Heartbeat heartbeat{};
		EncoderEstimates encoder{};
		uint64_t heartbeat_timestamp{},encoder_timestamp{};
		float applied_setpoint{};
	} _axes[2];
	struct Detail { bool trip{}; } _detail[2];
	Param<int> _param_node_right{0},_param_node_left{1},_param_right_sign{1},_param_left_sign{-1},
		_param_watchdog_ms{250},_param_command_timeout_ms{100},_param_balance{0},_param_bal_shdw{0},
		_param_control_mode{2},_param_heartbeat_timeout_ms{100},_param_feedback_timeout_ms{100};
	Param<float> _param_max_velocity{10},_param_velocity_slew{10},_param_max_torque{0},_param_torque_slew{0};
	uint64_t _last_output_update{},_state_transition_timestamp{},_last_idle_command{};
	static constexpr uint64_t IdleRepeatUs=100000;
	int _fd{1};
	std::vector<Frame> tx;
	bool fail{},offline{};
	int drop{-1},attempts{};
	uint64_t _last_control_update{};
	static constexpr uint64_t ClosedLoopEntryTimeoutUs=1000000;
	uint8_t _fault_id{};
	char _fault_reason[96]{};
	bool drive(uint64_t,float,float);
	bool axes_closed_loop(uint64_t) const;
	bool transmit(const Frame &f) {
		if (attempts++==drop || offline || fail) {fail=false;return false;}
		tx.push_back(f);return true;
	}
	bool transmit_both(const Frame&,const Frame&);
	bool send_zero_and_idle();
	bool send_setpoints(float,float);
	bool configuration_valid() const;
	bool axes_ready(uint64_t) const;
	float slew(unsigned,float,float,uint64_t);
	uint8_t configured_node(unsigned) const;
	void enter_fault(const char *,uint8_t=1);
	void bench(uint64_t,bool,bool,uint64_t);
	void refresh() {for(auto &a:_axes) a.encoder_timestamp=a.heartbeat_timestamp=clock_us;}
	void command(unsigned motor) {_wheel_test._actuator_test_sub.data.push_back({clock_us,uint16_t(101+motor),1.f,1,100});}
	void check_idle() const {
		assert(tx.size()>=4);
		for(unsigned i=0;i<2;i++) {
			const auto &z=tx[tx.size()-4+i], &idle=tx[tx.size()-2+i];
			assert(node_id(z.id)==i && command_type(z)==Command::SetInputVelocity && get_le<float>(z.data)==0);
			assert(node_id(idle.id)==i && command_type(idle)==Command::SetAxisRequestedState && idle.data[0]==1);
		}
	}
	static Command command_type(const Frame &f) {return odrive_can::command(f.id);}
};
CPP
sed -n -E '/^(void|bool|float|uint8_t) ODriveCAN::(service_links|stop_once|drive|enter_fault|axes_closed_loop|transmit_both|send_zero_and_idle|send_setpoints|configuration_valid|axes_ready|slew|configured_node)\(/,/^}/p' ODriveCAN.cpp >>"$work/bench.cpp"
sed -n '/^void ODriveCAN::bench(/,/^}/p' Balance.cpp >>"$work/bench.cpp"
cat >>"$work/bench.cpp" <<'CPP'
#ifdef TEST_DRIVE_BOUNDARY
#include "DriveIO.test.inc"
#endif
int main() {
#ifdef TEST_DRIVE_BOUNDARY
#include "DriveBoundaryCases.inc"
#endif
	// Sustain both idle watchdogs for two seconds. Never feed either from
	// incomplete feedback or after loss of idle, reply or session authority.
	for (unsigned scenario = 0; scenario < 6; ++scenario) {
		ODriveCAN d;
		d._session = ron::Session::Shadow;
		clock_us = 1000000;
		uint64_t last[2]{clock_us, clock_us};
		for (unsigned tick = 0; tick < 600; ++tick) {
			clock_us += 4000;
			for (unsigned i : {0u, 1u}) {
				auto &a = d._axes[i];
				a.heartbeat.axis_state = 1;
				a.heartbeat_timestamp = a.encoder_timestamp = clock_us;
				if (tick < 500 || scenario != 5 || i == 0) { d._link[i].reply(clock_us); }
			}
			if (tick >= 500) {
				if (scenario == 0) { d._axes[1].heartbeat.axis_state = 8; }
				if (scenario == 1) { d._axes[1].encoder_timestamp = 0; }
				if (scenario == 2) { d._axes[0].heartbeat.axis_error = 2048; }
				if (scenario == 3) { d._revoked = true; }
				if (scenario == 4) { d._detail[0].trip = true; }
			}
			d.service_links(clock_us);
			for (const auto &f : d.tx) {
				assert(f.remote_request && command(f.id) == Command::GetMotorError && f.length == 8);
				assert(node_id(f.id) < 2 && (tick < 500 || (scenario == 5 && tick < 560)));
				last[node_id(f.id)] = clock_us;
			}
			d.tx.clear();
			if (tick < 500) {
				for (auto t : last) { assert(clock_us - t <= 100000); }
			}
		}
		if (scenario == 5) { assert(d._link[1].isolated); }
	}
	// Use the real service_links, enter_fault and stop_once paths with simulated
	// per-axis response timestamps. Keep ticking after loss of motion authority.
	for(unsigned bad:{0u,1u}) for(unsigned scenario=0;scenario<9;++scenario) {
		ODriveCAN d;
		clock_us=1000000;
		d._session=ron::Session::Hardware;
		d._state=ODriveCAN::DriverState::Active;
		for(auto &a:d._axes) a.heartbeat.axis_state=8;
		d.refresh();
		if(scenario==6) d.drop=bad;
		d.service_links(clock_us);
		assert(d.tx.empty());
		if(scenario==0 || scenario==1 || scenario==7) d.enter_fault("controller absent",11);
		const bool healthy_stop=scenario==0 || scenario==7;
		unsigned polls[2]{},stops[2]{};
		for(unsigned tick=1;tick<=200;++tick){
			clock_us+=4000;
			for(unsigned i:{0u,1u}){
				auto &a=d._axes[i];
				if(i!=bad || scenario!=2) a.encoder_timestamp=clock_us;
				if(i!=bad || scenario!=3) a.heartbeat_timestamp=clock_us;
				if(d._revoked && !(i==bad && scenario==1)) a.heartbeat.axis_state=1;
				if(i==bad && scenario==7) a.heartbeat.axis_error=2048;
				auto &link=d._link[i];
				if(link.requested && link.answered<link.requested && scenario!=8
				   && (i!=bad || (scenario!=4 && (scenario!=5 || clock_us-link.requested>80000))))
					link.answered=clock_us;
			}
			d.service_links(clock_us);
			if(tick==100 && !healthy_stop) {
				// A late response cannot undo isolation or renew motion authority.
				d._axes[bad].heartbeat.axis_state=1;
				d._link[bad].answered=clock_us;
				d.stop_once();
			}
			for(const auto &f:d.tx) {
				const auto i=node_id(f.id);
				assert(i<2);
				if(f.remote_request) {
					assert(command(f.id)==Command::GetMotorError && f.length==8);
					if(tick>80) ++polls[i];
				} else {
					assert(tick<=80);
					if(command(f.id)==Command::SetAxisRequestedState) {
						assert(f.data[0]==1); ++stops[i];
					} else {
						assert(command(f.id)==Command::SetInputVelocity && get_le<float>(f.data)==0.f);
					}
				}
			}
			d.tx.clear();
		}
		assert(d._revoked && d._state==ODriveCAN::DriverState::FaultLatched);
		assert(stops[0]==1 && stops[1]==1);
		assert(d._link[bad].isolated==!healthy_stop);
		assert(d._link[1-bad].isolated==(scenario==8));
		assert(healthy_stop ? polls[bad]>=4 : polls[bad]==0);
		assert(scenario==8 ? polls[1-bad]==0 : polls[1-bad]>=4);
	}
	// Shared ODrive with one reply slot. Drop one reply or all replies
	// on the selected axis. Verify the original deadline remains binding.
	for (auto session : {ron::Session::Recover, ron::Session::Hardware, ron::Session::Query})
	for (unsigned bad : {0u, 1u}) for (bool silent : {false, true}) {
		ODriveCAN d;
		d._session = session;
		for (auto &a : d._axes) { a.heartbeat.axis_state = 1; }
		unsigned queries[2]{};
		uint64_t last = 0, first = 0;
		for (unsigned tick = 0; tick < 250; ++tick) {
			clock_us = 1000000 + 4000 * tick;
			d.refresh();
			d.service_links(clock_us);
			if (!d._revoked) assert(d.tx.size() <= 1);
			for (const auto &q : d.tx) {
				if (!q.remote_request) { assert(silent && session == ron::Session::Hardware && d._revoked); continue; }
				assert(command(q.id) == Command::GetMotorError);
				assert(clock_us - last >= 12000);
				last = clock_us;
				const auto i = node_id(q.id);
				++queries[i];
				if (i == bad && queries[i] == 1) { first = clock_us; }
				if (i == bad && (silent || queries[i] == 1)) { continue; }
				d._link[i].reply(clock_us + 1000);
				d._link[i].reply(clock_us + 1500);
				assert(d._link[i].answered == clock_us + 1000);
			}
			d.tx.clear();
		}
		auto &l = d._link[bad];
		assert(!d._link[1-bad].isolated && queries[1-bad] >= 9);
		assert(l.retries == 1 && l.isolated == silent);
		if (silent) {
			assert(l.failure == ron::DriveLink::Failure::Reply && queries[bad] == 2);
			assert(l.failed_at == first + 124000);
			l.reply(clock_us);
			assert(!l.confirmed(clock_us));
		} else {
			assert(l.replies >= 9 && !l.failed_at);
		}
	}
	// Real torque path, fake transport. Fail each write separately or lose the bus.
	for (int fault=0; fault<8; ++fault) {
		ODriveCAN d;
		clock_us=1000000;
		d._session=ron::Session::Hardware;
		d._state=ODriveCAN::DriverState::Active;
		d._param_control_mode.v=1;
		d._param_max_torque.v=8;
		d._param_torque_slew.v=250;
		d._last_control_update=clock_us;
		for (auto &a:d._axes) a.heartbeat.axis_state=8;
		d.refresh();
		d.drive(clock_us,1.f,-1.f);
		assert(d.tx.size()==2 && d._state==ODriveCAN::DriverState::Active);
		d.tx.clear(); d.attempts=0;
		if (fault<2) d.drop=fault;
		else if (fault==2) d.offline=true;
		else if (fault==3) d._last_control_update-=100001;
		else {
			auto &a=d._axes[fault%2];
			Frame hb{make_id(fault%2,Command::Heartbeat),8,{}};
			hb.data[4]=fault<6 ? 8 : 1;
			hb.data[0]=fault<6 ? 64 : 0;
			assert(parse_heartbeat(hb,a.heartbeat));
		}
		d.drive(clock_us,1.f,-1.f);
		assert(d._state==ODriveCAN::DriverState::FaultLatched);
		assert(d.attempts==(fault<3?6:4));
		if (d.offline) { assert(d.tx.empty()); }
		else {
			assert(d.tx.size()==(fault<2?5u:4u));
			if (fault<2) assert(node_id(d.tx[0].id)==1-fault);
			for(unsigned i=0;i<2;i++) {
				const auto &z=d.tx[d.tx.size()-4+i], &idle=d.tx[d.tx.size()-2+i];
				assert(node_id(z.id)==i && command(z.id)==Command::SetInputTorque && get_le<float>(z.data)==0);
				assert(node_id(idle.id)==i && command(idle.id)==Command::SetAxisRequestedState && idle.data[0]==1);
			}
		}
		d.offline=false;d.drop=-1;d.tx.clear();d.refresh();
		d._last_control_update=clock_us;
		for(auto &a:d._axes){a.heartbeat.axis_state=8;a.heartbeat.axis_error=0;}
		d.drive(clock_us,1.f,-1.f);
		assert(d.tx.empty() && d._state==ODriveCAN::DriverState::FaultLatched);
	}
	for(unsigned wheel:{0u,1u}) {
		ODriveCAN d;
		clock_us=1000000;
		for (auto &link:d._link) {link.requested=clock_us-96000;link.reply(clock_us-95000);}
		d._bench.opened=clock_us-4000;
		for(auto &a:d._axes) a.heartbeat.axis_state=1;
		d.refresh();d.command(wheel);
		for(int i=0;i<12;i++) {
			auto blocked=d;
			if(i==0) blocked._param_watchdog_ms.v=0;
			if(i==1) blocked._param_bal_shdw.v=1;
			if(i==2) blocked._param_balance.v=1;
			if(i==3) blocked._wheel_test._actuator_test_sub.skip=1;
			auto &request=blocked._wheel_test._actuator_test_sub.data.front();
			if(i==4) request.value=0;
			if(i==5) request.value=NAN;
			if(i==6) request.timeout_ms=0;
			if(i==7) request.timestamp++;
			if(i==8) blocked.command(1-wheel);
			if(i==9) blocked._link[wheel].replies=0;
			if(i==10) request.function=103;
			if(i==11) blocked._link[wheel].requested=clock_us-90000;
			blocked.bench(clock_us,true,false,4000);
			assert(blocked._bench.phase==3);
			blocked.check_idle();
		}
		d.bench(clock_us,true,false,4000);
		assert(d._bench.motor==wheel+1);
		assert(d._bench.phase==1 && d.tx.size()==7);
		assert(node_id(d.tx.back().id)==wheel && d.tx.back().data[0]==8);
		d._axes[wheel].heartbeat.axis_state=8;
		unsigned queries[2]{};
		for(int n=1;n<=100;n++) {
			clock_us+=4000;d.refresh();
			const auto before=d.tx.size();
			d.service_links(clock_us);
			for(auto j=before;j<d.tx.size();++j) {
				const auto &q=d.tx[j];
				assert(q.remote_request && command(q.id)==Command::GetMotorError && q.length==8);
				++queries[node_id(q.id)];
				d._link[node_id(q.id)].answered=clock_us+1;
			}
			if(n%10==0) d.command(wheel);
			// Backdrive for 60 ms through 0.03 turns on each wheel.
			if(n>=85) {
				auto &e=d._axes[wheel].encoder;
				e.velocity_turns_s=wheel?.5f:-.5f;
				e.position_turns=e.velocity_turns_s*.004f*(n-85);
			}
			d.bench(clock_us,true,false,4000);
			assert(d._bench.phase==2 && d.tx.size()==7u+n+queries[0]+queries[1]);
			const auto &f=d.tx.back();
			assert(node_id(f.id)==wheel && command(f.id)==Command::SetInputVelocity);
			const float speed=get_le<float>(f.data)*(wheel?-1:1);
			assert(speed>0 && speed<=10.f/60.f && speed<=0.00201f*n);
			if(n==100) assert(speed==10.f/60.f);
		}
		clock_us+=4000;
		assert(queries[0]==4 && queries[1]==4);
		{
			auto below=d;
			below._axes[wheel].encoder.velocity_turns_s=wheel?-.999f:.999f;
			below.bench(clock_us,true,false,4000);
			assert(below._bench.phase==2 && !below._revoked);
		}
		{
			const float sign=wheel?-1.f:1.f;
			auto jitter=d;
			auto &e=jitter._axes[wheel].encoder;
			e.velocity_turns_s=-.80816f*sign;
			e.position_turns=-.00874f*sign;
			jitter.bench(clock_us,true,false,4000);
			assert(jitter._bench.phase==2 && !jitter._revoked);
			e.velocity_turns_s=0.f;
			jitter.bench(clock_us,true,false,4000);
			assert(jitter._bench.phase==2);
			e.position_turns=.1f*sign;
			jitter.bench(clock_us,true,false,4000);
			e.position_turns=.089f*sign;
			jitter.bench(clock_us,true,false,4000);
			assert(jitter._bench.phase==2 && !jitter._revoked && jitter._bench.stop==0);
			auto invalid=d;
			invalid._axes[wheel].encoder.position_turns=NAN;
			invalid.bench(clock_us,true,false,4000);
			assert(invalid._bench.stop==4);
			invalid.check_idle();
			auto entry=d;
			entry._bench.phase=1;
			entry._axes[wheel].encoder.velocity_turns_s=-.04f*sign;
			entry.bench(clock_us,true,false,4000);
			assert(entry._bench.stop==4);
			entry.check_idle();
		}
		for(int fault=0;fault<11;fault++) {
			auto bad=d;
			if(fault==0) bad._axes[wheel].encoder_timestamp-=31000;
			if(fault==1) bad._axes[1-wheel].heartbeat.axis_state=8;
			if(fault==2) bad._axes[wheel].heartbeat.axis_error=1;
			if(fault==3) bad.fail=true;
			if(fault==4) bad.command(1-wheel);
			if(fault==5) bad._axes[wheel].encoder.velocity_turns_s=wheel?1.f:-1.f;
			if(fault==6) bad._axes[1-wheel].encoder.velocity_turns_s=.1f;
			if(fault==10) bad._axes[wheel].encoder.velocity_turns_s=wheel?-1.f:1.f;
			if(fault==7) bad._parameter_update_sub.data.push_back({});
			bad.bench(clock_us,fault!=8,fault==9,4000);
			assert(bad._bench.phase==3);
			bad.check_idle();
			bad.refresh();bad.command(wheel);bad.bench(clock_us,true,false,4000);
			assert(bad._bench.phase==3);
			bad.check_idle();
		}
		for(int i=0;i<3;i++) {
			auto stop=d;
			if(i==0) {stop.command(wheel);stop._wheel_test._actuator_test_sub.data.back().action=0;}
			if(i==1) {clock_us+=100000;stop.refresh();stop.command(wheel);}
			if(i==2) {stop._bench.started=clock_us-1000000;stop.command(wheel);}
			stop.bench(clock_us,true,false,4000);
			assert(stop._revoked && stop._bench.phase==3);
			stop.check_idle();
		}
	}
}
CPP
sed -n '/^void ODriveCAN::restart_disarmed(/,/^}/p' ODriveCAN.cpp > "$work/DriveIO.test.inc"
tail -n +3 DriveIO.cpp >> "$work/DriveIO.test.inc"
g++ "${@:2}" -std=c++17 -DRON_UNIFIED -DRON_BALANCE -Wall -Wextra -Werror -I. "$work/bench.cpp" "$1" -o "$work/test"
"$work/test"
