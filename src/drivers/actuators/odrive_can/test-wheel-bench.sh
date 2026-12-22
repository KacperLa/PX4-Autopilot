#!/usr/bin/env bash
# Compile the actual work-item bench method against fake uORB, time and CAN.
set -euo pipefail
cd "$(dirname "$0")"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cat >"$work/bench.cpp" <<'CPP'
#include "Session.hpp"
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
	unsigned function;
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
template<class T> struct Param { T v; T get() const {return v;} };
struct ODriveCAN {
	enum class DriverState {Disarmed, WaitingForClosedLoop, Active, FaultLatched};
	DriverState _state{DriverState::Disarmed};
	ron::Session _session{ron::Session::Right};
	ron::Bench _bench{};
	Queue _test_sub, _parameter_update_sub;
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
	bool fail{};
	bool transmit(const Frame &f) {
		if (fail) {fail=false;return false;}
		tx.push_back(f);return true;
	}
	bool transmit_both(const Frame&,const Frame&);
	bool send_zero_and_idle();
	bool send_setpoints(float,float);
	bool configuration_valid() const;
	bool axes_ready(uint64_t) const;
	float slew(unsigned,float,float,uint64_t);
	uint8_t configured_node(unsigned) const;
	void enter_fault(const char *,uint8_t) {send_zero_and_idle();_state=DriverState::FaultLatched;}
	void bench(uint64_t,bool,bool,uint64_t);
	void refresh() {for(auto &a:_axes) a.encoder_timestamp=a.heartbeat_timestamp=clock_us;}
	void command(unsigned motor) {_test_sub.data.push_back({clock_us,101+motor,1.f,1,100});}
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
sed -n -E '/^(bool|float|uint8_t) ODriveCAN::(transmit_both|send_zero_and_idle|send_setpoints|configuration_valid|axes_ready|slew|configured_node)\(/,/^}/p' ODriveCAN.cpp >>"$work/bench.cpp"
sed -n '/^void ODriveCAN::bench(/,/^}/p' Balance.cpp >>"$work/bench.cpp"
cat >>"$work/bench.cpp" <<'CPP'
int main() {
	for(unsigned wheel:{0u,1u}) {
		ODriveCAN d;
		clock_us=1000000;
		d._session=wheel?ron::Session::Left:ron::Session::Right;
		d._bench.motor=wheel+1;
		d._bench.opened=clock_us-4000;
		for(auto &a:d._axes) a.heartbeat.axis_state=1;
		d.refresh();d.command(wheel);
		for(int i=0;i<4;i++) {
			auto blocked=d;
			if(i==0) blocked._param_watchdog_ms.v=0;
			if(i==1) blocked._param_bal_shdw.v=1;
			if(i==2) blocked._param_balance.v=1;
			if(i==3) blocked._test_sub.skip=1;
			blocked.bench(clock_us,true,false,4000);
			assert(blocked._bench.phase==3);
			blocked.check_idle();
		}
		d.bench(clock_us,true,false,4000);
		assert(d._bench.phase==1 && d.tx.size()==7);
		assert(node_id(d.tx.back().id)==wheel && d.tx.back().data[0]==8);
		d._axes[wheel].heartbeat.axis_state=8;
		for(int n=1;n<=60;n++) {
			clock_us+=4000;d.refresh();
			if(n%10==0) d.command(wheel);
			d.bench(clock_us,true,false,4000);
			assert(d._bench.phase==2 && d.tx.size()==7u+n);
			const auto &f=d.tx.back();
			assert(node_id(f.id)==wheel && command(f.id)==Command::SetInputVelocity);
			const float speed=get_le<float>(f.data)*(wheel?-1:1);
			assert(speed>0 && speed<=0.1f && speed<=0.00201f*n);
		}
		clock_us+=4000;
		for(int fault=0;fault<10;fault++) {
			auto bad=d;
			if(fault==0) bad._axes[wheel].encoder_timestamp-=31000;
			if(fault==1) bad._axes[1-wheel].heartbeat.axis_state=8;
			if(fault==2) bad._axes[wheel].heartbeat.axis_error=1;
			if(fault==3) bad.fail=true;
			if(fault==4) bad.command(1-wheel);
			if(fault==5) bad._axes[wheel].encoder.velocity_turns_s=wheel?.1f:-.1f;
			if(fault==6) bad._axes[1-wheel].encoder.velocity_turns_s=.1f;
			if(fault==7) bad._parameter_update_sub.data.push_back({});
			bad.bench(clock_us,fault!=8,fault==9,4000);
			assert(bad._bench.phase==3);
			bad.check_idle();
			bad.refresh();bad.command(wheel);bad.bench(clock_us,true,false,4000);
			assert(bad._bench.phase==3);
			bad.check_idle();
		}
	}
}
CPP
g++ -std=c++17 -DRON_UNIFIED -Wall -Wextra -Werror -I. "$work/bench.cpp" "$1" -o "$work/test"
"$work/test"
