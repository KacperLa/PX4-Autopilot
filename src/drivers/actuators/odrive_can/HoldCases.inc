// Host test using production PX4 topic layouts, without a motor or serial link.
#include "RonHold.hpp"
#include "WheelAid.hpp"
#include "../../../modules/commander/HealthAndArmingChecks/RonBalanceHold.hpp"
#include <uORB/topics/ron_odometry.h>
#include <uORB/topics/ron_balance_status.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/failsafe_flags.h>
#include <uORB/topics/actuator_armed.h>

static void hold_cases()
{
	constexpr uint64_t now = 1000000;
	vehicle_status_s s{};
	actuator_armed_s a{};
	a.timestamp = s.timestamp = now;
	s.armed_time = now - 200000;
	s.arming_state = s.ARMING_STATE_ARMED;
	s.vehicle_type = s.VEHICLE_TYPE_ROVER;
	s.nav_state = s.NAVIGATION_STATE_AUTO_LOITER;
	a.armed = true;
	assert(ron::gate(now,a,s,true,false,false,true) == ron::Gate::Run);
	assert(ron::gate(now,a,s,true,true,false,true) == ron::Gate::Fault);
	assert(ron::gate(now,a,s,true,false,false,false) == ron::Gate::Fault);
	for (int i=0;i<7;++i) {
		auto t=s;
		auto b=a;
		if (i==0) { t.failsafe=true; }
		if (i==1) { b.kill=true; }
		if (i==2) { b.termination=true; }
		if (i==3) { b.lockdown=true; }
		if (i==4) { t.timestamp=1; }
		if (i==5) { t.nav_state=t.NAVIGATION_STATE_AUTO_RTL; }
		if (i==6) { b.in_esc_calibration_mode=true; }
		assert(ron::gate(now,b,t,true,false,false,true)==ron::Gate::Fault);
	}
	for (int i=0;i<10;++i) {
		auto t=s;
		ron_balance_status_s b{};
		b.state=2; b.flags=37; b.timestamp=now;
		failsafe_flags_s f{};
		f.mode_req_global_position=f.mode_req_local_position=f.mode_req_local_alt=~0u;
		f.mode_req_attitude=f.mode_req_angular_velocity=~0u;
		if (i==1) { b.flags=5; }
		if (i==2) { b.timestamp=now-100001; }
		if (i==3) { t.vehicle_type=t.VEHICLE_TYPE_FIXED_WING; }
		if (i==4) { t.arming_state=t.ARMING_STATE_DISARMED; }
		if (i==5) { b.fault=3; }
		if (i==6) { b.state=1; }
		if (i==7) { t.armed_time=now; }
		if (i==8) { b.timestamp=now+1; }
		if (i==9) { t.in_transition_mode=true; }
		ron_balance_requirements(now,t,b,f);
		const uint32_t expected=i ? ~0u : ~(1u<<s.NAVIGATION_STATE_AUTO_LOITER);
		assert(f.mode_req_global_position==expected && f.mode_req_local_position==expected && f.mode_req_local_alt==expected);
		assert(f.mode_req_prevent_arming==~expected);
		assert(f.mode_req_attitude==~0u && f.mode_req_angular_velocity==~0u);
	}
	ron_odometry_s o{};
	o.timestamp_sample=now; o.segment_start=now-1000; o.valid=true;
	o.speed_m_s=.5f;
	vehicle_odometry_s ev{};
	ron::WheelAid aid{};
	assert(aid.sample(now,o,0,0,ev));
	assert(ev.velocity_frame==ev.VELOCITY_FRAME_BODY_FRD && ev.velocity[0]==.5f && ev.timestamp_sample==now);
	assert(std::isnan(ev.position[0]) && std::isnan(ev.q[0]) && std::isnan(ev.angular_velocity[0]));
	assert(!aid.sample(now,o,0,0,ev));
	o.timestamp_sample+=20000;
	assert(aid.sample(o.timestamp_sample,o,.1f,0,ev) && ev.velocity[2]>0.f);
	o.yaw_residual_rad=.1f;
	assert(!aid.sample(o.timestamp_sample,o,0,0,ev));
	o.yaw_residual_rad=0; o.timestamp_sample+=20000;
	assert(aid.sample(o.timestamp_sample,o,0,0,ev) && ev.reset_counter==1);
	assert(!aid.sample(o.timestamp_sample+30001,o,0,0,ev));
	for (int i=0;i<5;++i) {
		auto p=o;
		ron::Hold h;
		auto step=[&](){return h.speed(p.timestamp_sample,p,.1f,1.f,.5f);};
		assert(step()==0.f && !h.anchored());
		p.speed_m_s=0;
		for (unsigned j=0;j<15;++j) { p.timestamp_sample+=20000; assert(step()==0.f); }
		assert(h.anchored());
		p.x_m=.04f;
		assert(step()<0.f && step()>=-.05f);
		p.x_m=-.04f;
		assert(step()>0.f);
		if (i==0) { p.segment_start++; }
		if (i==1) { p.x_m=.2f; }
		if (i==2) { p.valid=false; }
		if (i==3) { p.yaw_residual_rad=.08f; }
		if (i==4) { p.x_m=NAN; }
		assert(step()==0.f && !h.anchored());
		p=o;
		assert(step()==0.f && !h.anchored());
	}
}
