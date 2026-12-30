#!/usr/bin/env bash
# Exercise the real open/write/close methods with NuttX's per-open reader rule.
set -euo pipefail
cd "$(dirname "$0")"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cat > "$work/test.cpp" <<'CPP'
#include "CANSimple.hpp"
#include "BalanceCg.hpp"
#include "Session.hpp"
#include "DriveLink.hpp"
#include "DiagnosticRequest.hpp"
#include "DriveDiagnostics.hpp"
#include "WheelJournal.hpp"
#include <cassert>
#include <deque>
#include <cmath>
#include <cfloat>
#define PX4_ISFINITE(x) std::isfinite(x)
#include <initializer_list>
#include <cerrno>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#define PX4_OK 0
#define PX4_ERR(...) ((void)0)
#define CANIOC_GET_BITTIMING 1
#define CAN_MSGLEN(n) (3u+(n))
struct canioc_bittiming_s { unsigned bt_baud; };
struct can_msg_s {
	struct { unsigned ch_id, ch_dlc, ch_rtr; } cm_hdr;
	uint8_t cm_data[8];
};
static std::deque<can_msg_s> incoming;
using hrt_abstime = uint64_t;
static uint64_t hrt_absolute_time() {return 250000;}
static ssize_t test_read(int fd, void *p, size_t n) {
	assert(fd == 11 && n == sizeof(can_msg_s));
	if (incoming.empty()) {errno = EAGAIN; return -1;}
	auto msg = incoming.front();
	incoming.pop_front();
	memcpy(p, &msg, n);
	return CAN_MSGLEN(msg.cm_hdr.ch_dlc);
}
static int opens, closes, writes, last_access;
static bool fail_open, has_reader;
static int can_devinit() { return 0; }
static int test_open(const char *, int flags) {
	assert(flags & O_NONBLOCK);
	if (fail_open) { return -1; }
	++opens;
	last_access = flags & O_ACCMODE;
	has_reader = last_access == O_RDWR;
	return 11;
}
static int test_close(int fd) { assert(fd == 11); ++closes; return 0; }
static int test_ioctl(int, int, unsigned long) { return -1; }
static ssize_t test_write(int fd, const void *buf, size_t n) {
	assert(fd == 11 && has_reader);
	const auto &h = static_cast<const can_msg_s *>(buf)->cm_hdr;
	assert(n == CAN_MSGLEN(h.ch_rtr ? 0 : h.ch_dlc));
	if (h.ch_rtr) { assert(h.ch_dlc == 4 || h.ch_dlc == 8); }
	++writes;
	return n;
}
struct parameter_update_s {};
struct FloatParam {
    float cached{},live{};
    float get() const {return cached;}
    const float &reference() const {return cached;}
    const float *handle() const {return &live;}
    void set(float n){cached=n;}
};
static inline int param_get(const float *p,float *v){*v=*p;return 0;}
struct FakeParam {
	int cached{}, live{};
	int get() const {return cached;}
	const int &reference() const {return cached;}
	const int *handle() const {return &live;}
	void set(int n){cached=n;}
};
static inline int param_get(const int *p, int *v) { *v = *p; return 0; }
struct ODriveCAN {
	ron::Session _session{ron::Session::Hardware};
	bool _revoked{}, _clear_window{};
	ron::DriveLink _link[2]{};
	void service_links(uint64_t) {}
	uint8_t configured_node(unsigned n) const { return n; }
	ron::WheelJournal _journal{};
	ron::DriveDetail _detail[2]{};
	struct { unsigned rx_errors{}, tx_frames{}; } _diag;
	unsigned _rx_frame_count{};
	static constexpr unsigned AxisCount = 2;
	struct Axis {
		odrive_can::Heartbeat heartbeat{};
		odrive_can::EncoderEstimates encoder{};
		uint64_t heartbeat_timestamp{}, encoder_timestamp{};
		float applied_setpoint{};
	} _axes[2];
	bool disarmed{true};
	bool session_disarmed() { return disarmed; }
	struct {
		bool pending{};
		bool updated() const {return pending;}
		bool update(parameter_update_s *) {pending=false;return true;}
	} _parameter_update_sub;
	bool _boot_wait{}, _boot_poll{};
	bool _config_changed{};
	bool configuration_changed();
	bool reload_gain(hrt_abstime);
CPP
# Mirror every cached driver parameter and check each can trip the guard.
params=$(sed -nE 's/.*\) (_param_[a-z0-9_]+),?$/\1/p' ODriveCAN.hpp)
test -n "$params"
for name in $params; do
 case "$name" in _param_kp|_param_kd|_param_kv|_param_ky|_param_trim|_param_max_torque|_param_speed_limit|_param_torque_slew|_param_tilt|_param_rate_limit|_param_deadzone|_param_hold_p) echo "FloatParam $name;";; *) echo "FakeParam $name;";; esac
done >> "$work/test.cpp"
cat >> "$work/test.cpp" <<'CPP'

	uint64_t _last_feedback{}, _last_idle_command{};
	static constexpr uint64_t CommandPeriodUs = 20000;
	void diagnostics(uint64_t, bool clear_allowed) {assert(clear_allowed == (disarmed && _session == ron::Session::Recover && !_config_changed));}
	void publish_snapshot(uint64_t) {}
	unsigned published{};
	void publish_feedback(uint64_t) { ++published; }
	void publish_esc_status(uint64_t) {}
	void receive_frames();
	void monitor();
	bool send_zero_and_idle();
	bool send_setpoints(float,float) {assert(false);return false;}
	bool transmit_both(odrive_can::Frame, odrive_can::Frame) {assert(false);return false;}
	int _fd{-1}, _can_baud{}, _last_tx_errno{}, _tx_error_count{}, _tx_write_error_count{};
	ssize_t _last_write_result{};
	bool open_can();
	void close_can();
	bool transmit(const odrive_can::Frame &);
};
#define read test_read
#define open test_open
#define close test_close
#define ioctl test_ioctl
#define write test_write
CPP
sed -n '/^void ODriveCAN::receive_frames()/,/^}/p' ODriveCAN.cpp >> "$work/test.cpp"
sed -n '/^bool ODriveCAN::reload_gain(/,/^}/p; /^bool ODriveCAN::configuration_changed()/,/^}/p; /^void ODriveCAN::monitor()/,/^}/p; /^bool ODriveCAN::send_zero_and_idle()/,/^}/p' ODriveCAN.cpp >> "$work/test.cpp"
sed -n '/^bool ODriveCAN::open_can()/,/^}/p; /^void ODriveCAN::close_can()/,/^}/p; /^bool ODriveCAN::transmit(/,/^}/p' ODriveCAN.cpp >> "$work/test.cpp"
cat >> "$work/test.cpp" <<'CPP'
int main() {
	ODriveCAN driver;
CPP
for name in $params; do
    echo "{ ODriveCAN d; d.$name.live = 1; d._parameter_update_sub.pending = true; assert(d.configuration_changed()); }"
done >> "$work/test.cpp"
cat >> "$work/test.cpp" <<'CPP'
	{
		ODriveCAN d;
		d._session = ron::Session::Sim;
		d._param_node_left.live = 5;
		d._param_watchdog_ms.live = 250;
		d._parameter_update_sub.pending = true;
		assert(!d.configuration_changed());
		d._param_radius.live = 1;
		d._parameter_update_sub.pending = true;
		assert(d.configuration_changed());
	}
	{
		ODriveCAN d;
		d._param_control_mode=d._param_balance={1,1};
		d._param_kp=d._param_kd=d._param_kv={1,1};
		for(auto &a:d._axes){a.heartbeat.axis_state=1;a.encoder_timestamp=250000;}
		for(auto &l:d._link)l.answered=249000;
		d._param_max_torque={.04f,.04f};
		d._param_tilt={.3f,.3f};
		d._param_rate_limit={4,4};
		d._param_bal_sat=d._param_dwell={500,500};
		d._param_bal_run={160,160};
		d._param_speed_limit=d._param_torque_slew={1,1};
		// Several button presses arrive as one absolute value, under the same interlocks.
		const auto verify = [&](auto field, auto value, auto outside) {
			auto t=d;
			(t.*field).live=value;
			t._parameter_update_sub.pending=true;
			for(int i=0;i<4;i++){
				auto b=t;
				if(i==0)b.disarmed=false;
				if(i==1)(b.*field).live=outside;
				if(i==2)b._param_ky.live=1;
				if(i==3)b._axes[0].heartbeat.axis_state=8;
				assert(!b.reload_gain(250000) && b.configuration_changed());
			}
			assert(t.reload_gain(250000) && (t.*field).get()==(t.*field).live);
		};
		verify(&ODriveCAN::_param_bal_run,200,501);
		verify(&ODriveCAN::_param_bal_sat,450,99);
		verify(&ODriveCAN::_param_dwell,650,249);
		verify(&ODriveCAN::_param_deadzone,.006f,.011f);
		verify(&ODriveCAN::_param_hold_p,.07f,1.01f);
		verify(&ODriveCAN::_param_tilt,.25f,.36f);
		verify(&ODriveCAN::_param_rate_limit,3.7f,5.1f);
		for(auto field:{&ODriveCAN::_param_torque_slew,&ODriveCAN::_param_speed_limit,&ODriveCAN::_param_trim}){
			for(float delta:{-.05f,.05f}){
				auto t=d;
				t._parameter_update_sub.pending=true;
				(t.*field).live+=delta;
				for(int i=0;i<6;++i){
					auto b=t;
					if(i==0)b.disarmed=false;
					if(i==1)(b.*field).live=field==&ODriveCAN::_param_trim ? .16f : 0.f;
					if(i==2)(b.*field).live=NAN;
					if(i==3)b._param_ky.live=1;
					if(i==4)b._axes[1].encoder.velocity_turns_s=.04f;
					if(i==5)b._axes[0].heartbeat.axis_state=8;
					assert(!b.reload_gain(250000) && b.configuration_changed());
				}
				assert(t.reload_gain(250000) && (t.*field).get()==(t.*field).live);
			}
		}
		for(float value:{.01f,.05f,.09f}){
			auto t=d;
			t._param_max_torque.live=value;
			t._parameter_update_sub.pending=true;
			for(int i=0;i<10;i++){
				auto b=t;
				if(i==0)b.disarmed=false;
				if(i==1)b._param_max_torque.live=0.f;
				if(i==2)b._param_max_torque.live=NAN;
				if(i==3)b._param_max_torque.live=101.f;
				if(i==4)b._param_kp.live=2;
				if(i==5)b._axes[1].encoder.velocity_turns_s=.04f;
				if(i==6)b._axes[0].heartbeat.axis_state=8;
				if(i==7)b._param_max_torque={0,.01f};
				if(i==8)b._param_torque_slew.live=1.01f;
				if(i==9)b._revoked=true;
				assert(!b.reload_gain(250000) && b.configuration_changed());
			}
			assert(t.reload_gain(250000) && t._param_max_torque.get()==value);
		}
		d._param_kp.live=2;
		d._parameter_update_sub.pending=true;
		for(int i=0;i<11;++i){
			auto bad=d;
			if(i==0)bad.disarmed=false;
			if(i==1)bad._revoked=true;
			if(i==2)bad._param_kp.live=0;
			if(i==3)bad._param_kp.live=NAN;
			if(i==4)bad._param_ky.live=1;
			if(i==5)bad._param_speed_limit.live=1.01f;
			if(i==6)bad._axes[0].encoder.velocity_turns_s=.04f;
			if(i==7)bad._link[1].isolated=true;
			if(i==8)bad._axes[1].heartbeat.axis_state=8;
			if(i==9)bad._session=ron::Session::Shadow;
			if(i==10)bad._boot_wait=true;
			assert(!bad.reload_gain(250000) && bad.configuration_changed());
		}
		assert(d.reload_gain(250000) && !d.configuration_changed() && d._param_kp.get()==2.f);
	}
	auto frame = odrive_can::set_input_torque(0, 0.f);
	fail_open = true;
	assert(!driver.open_can() && !driver.transmit(frame));
	fail_open = false;
	for (int i = 0; i < 2; ++i) {
		assert(driver.open_can());
		driver._boot_wait = true;
		assert(!driver.transmit(odrive_can::set_input_torque(0, 1.f)));
		assert(!driver.transmit(odrive_can::set_axis_state(1, odrive_can::AxisState::ClosedLoopControl)));
		assert(!driver.transmit({3,8,{},true}));
		driver._boot_wait = false;
		assert(driver.transmit(frame));
		odrive_can::Frame rtr{3,4,{},true};
		assert(driver.transmit(rtr));
		rtr.length = 8;
		assert(driver.transmit(rtr));
		driver.close_can();
		driver.close_can();
		assert(!driver.transmit(frame));
	}
	assert(opens == 2 && closes == 2 && writes == 6);
	{ auto d=driver; d._fd=11; d._boot_wait=d._boot_poll=true;
		for(unsigned id=0;id<64;++id){
			assert(d.transmit({uint16_t(id),8,{},true})==(id==3||id==35));
			assert(!d.transmit({uint16_t(id),0,{},false}));
			assert(!d.transmit({uint16_t(id),8,{},false}));
		}
		d._clear_window=true; assert(d.transmit({24,0,{},false}));
		d.disarmed=false; assert(!d.transmit({24,0,{},false}));
	}
	for (auto mode : {ron::Session::Sim, ron::Session::Off}) {
		driver._session = mode;
		assert(!driver.open_can());
		assert(opens == 2);
		driver._fd = 11; // A stale descriptor must never be enough.
		assert(!driver.transmit(odrive_can::set_input_torque(0, 1.f)));
		driver._fd = -1;
	}
	driver._session = ron::Session::Hardware;
	driver._revoked = true;
	assert(driver.open_can());
	driver._link[0].isolated = true;
	driver._link[1].stopping = 1;
	for(unsigned id=0;id<64;++id) {
		for(unsigned size:{0u,4u,8u}) for(bool remote:{false,true})
			assert(!driver.transmit({uint16_t(id),uint8_t(size),{},remote}));
	}
	driver._link[1].stopping=0;
	for(unsigned id=0;id<64;++id) {
		assert(driver.transmit({uint16_t(id),8,{},true}) == (id==35));
		assert(!driver.transmit({uint16_t(id),8,{},false}));
	}
	assert(!driver.send_zero_and_idle());
	driver._link[0]={};
	driver._revoked=false;
	driver.close_can();
	driver._session = ron::Session::Shadow;
	assert(driver.open_can() && last_access == O_RDWR);
	assert(!driver.transmit(frame));
	assert(!driver.transmit(odrive_can::set_input_velocity(0, .1f)));
	// Only GetMotorError RTRs for the mapped pair can pass in shadow.
	driver._clear_window = true;
	for (unsigned id = 0; id <= 0x7ff; ++id) {
		for (unsigned len : {0u, 4u, 8u}) {
			for (bool rtr : {false, true}) {
				const bool allowed = rtr && len == 8 && (id == 3 || id == 35);
				assert(driver.transmit({uint16_t(id), uint8_t(len), {}, rtr}) == allowed);
			}
		}
	}
	driver._clear_window = false;
	for (bool *block : {&driver._revoked, &driver._config_changed, &driver._link[0].isolated}) {
		*block = true;
		assert(!driver.transmit({3,8,{},true}));
		*block = false;
	}
	driver.disarmed = false;
	assert(!driver.transmit({3,8,{},true}));
	driver.disarmed = true;
	assert(!driver.send_zero_and_idle());
	assert(!driver.transmit(odrive_can::set_axis_state(1, odrive_can::AxisState::Idle)));
	driver.close_can();
	assert(writes == 12 && opens == 4 && closes == 4);
	for (auto session : {ron::Session::Monitor, ron::Session::Query, ron::Session::Recover}) {
		driver._session = session;
		assert(driver.open_can() && last_access == O_RDWR);
		const auto before = writes;
		driver._last_feedback = 0;
		const auto received = driver._rx_frame_count;
		const auto published = driver.published;
		for (unsigned axis : {0u, 1u, 2u}) {
			can_msg_s hb{{axis * 32 + 1, 8, 0}, {}};
			hb.cm_data[4] = 1;
			incoming.push_back(hb);
			can_msg_s enc{{axis * 32 + 9, 8, 0}, {}};
			const float velocity = axis == 0 ? 2.f : -3.f;
			memcpy(enc.cm_data + 4, &velocity, sizeof(velocity));
			incoming.push_back(enc);
			enc.cm_hdr.ch_rtr = 1;
			incoming.push_back(enc);
		}
		driver.monitor();
		assert(incoming.empty() && driver._rx_frame_count == received + 4);
		assert(driver.published == published + 1);
		for (auto &a : driver._axes) {
			assert(a.heartbeat.axis_state == 1 && a.heartbeat_timestamp && a.encoder_timestamp);
		}
		assert(driver._axes[0].encoder.velocity_turns_s == 2.f);
		assert(driver._axes[1].encoder.velocity_turns_s == -3.f);
		assert(!driver.send_zero_and_idle() && writes == before);

		for (unsigned id = 0; id < 2048; ++id) {
			for (bool rtr : {false, true}) {
				const unsigned cmd = id & 31;
				const bool allowed = session != ron::Session::Monitor && rtr && id < 64
					&& (cmd == 3 || cmd == 4 || cmd == 0x1d);
				assert(driver.transmit({uint16_t(id), 8, {}, rtr}) == allowed);
				assert(!driver.transmit({uint16_t(id), 4, {}, rtr}));
			}
		}
		assert(writes == before + (session != ron::Session::Monitor ? 6 : 0));
		for (unsigned id = 0; id < 2048; ++id) {
			assert(!driver.transmit({uint16_t(id), 0, {}, false}));
			driver._clear_window = true;
			const bool clear = session == ron::Session::Recover && id == 0x18;
			assert(driver.transmit({uint16_t(id), 0, {}, false}) == clear);
			assert(!driver.transmit({uint16_t(id), 0, {}, true}));
			driver._clear_window = false;
		}
		// A gyro notification leaves the session and clear permission intact.
		driver._parameter_update_sub.pending = true;
		driver.monitor();
		assert(!driver._config_changed && !driver._parameter_update_sub.pending && driver._fd == 11);
		// Remapping locks out clear without stopping traffic to the original pair.
		driver._param_node_right.live = 5;
		driver._parameter_update_sub.pending = true;
		driver.monitor();
		assert(driver._config_changed && !driver._revoked && driver._fd == 11);
		assert(driver._param_node_right.get() == 0);
		driver._clear_window = true;
		assert(!driver.transmit({0x18, 0, {}, false}));
		driver._clear_window = false;
		assert(driver.transmit({3, 8, {}, true}) == (session != ron::Session::Monitor));
		driver._param_node_right.live = 0;
		assert(driver.configuration_changed());
		driver._config_changed = false; // reset fixture
		driver.disarmed = false;
		driver.monitor();
		assert(driver._revoked && driver._fd < 0);
		driver.disarmed = true;
		assert(driver.open_can());
		assert(!driver.transmit({3, 8, {}, true}));
		driver._revoked = false;
		driver.close_can();
	}
}
CPP
g++ -std=c++17 -Wall -Wextra -Werror -I. "$work/test.cpp" -o "$work/test"
"$work/test"
