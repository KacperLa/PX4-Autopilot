#!/usr/bin/env bash
# Host check against the PX4-generated message layouts and actual Rust ABI.
set -euo pipefail
cd "$(dirname "$0")"
build=${1:-../../../../build/px4_fmu-v5_ron}
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
mkdir -p "$work/uORB"
cat > "$work/uORB/uORB.h" <<'CPP'
#pragma once
#include <cstdint>
#define __EXPORT
#define ORB_DECLARE(name)
#define ORB_ID(name) nullptr
struct orb_metadata;
CPP
mkdir -p "$work/drivers"
echo 'inline uint64_t hrt_absolute_time() { static uint64_t now=1; return ++now; }' > "$work/drivers/drv_hrt.h"
cat > "$work/uORB/Publication.hpp" <<'CPP'
#pragma once
#include <uORB/topics/ron_sim_reply.h>
#include <poll.h>
static ron_sim_reply_s response{};
static int orb_subscribe(void *) {return 1;}
static void orb_unsubscribe(int) {}
static int orb_copy(void *, int, ron_sim_reply_s *out) {*out=response;return 0;}
static int test_poll(pollfd *fd, int, int) {fd->revents=POLLIN;return 1;}
#define poll test_poll
static bool exchange_sample(const ron_control_sample_s &);
namespace uORB {
template<class T> struct Publication {
	explicit Publication(void *) {}
	bool publish(const T &sample) {return exchange_sample(sample);}
};
}
CPP
cat > "$work/test.cpp" <<'CPP'
#include "ControlStages.hpp"
#include "VirtualDrive.hpp"
#include "HilPipeline.hpp"
#include <cassert>
#include "HoldCases.inc"
#include <initializer_list>
static bool online=true;
static uint32_t generation=1;
extern "C" uint32_t ron_sim_generation() {return generation;}
static BalanceInput tuning{};
static bool exchange_sample(const ron_control_sample_s &sample) {
	if (!online) {return false;}
	static BalanceOutput previous{};
	if (!sample.sequence) {previous={};}
	auto in=ron::assemble(tuning,sample,previous,4000,sample.sequence!=0);
	auto result=ron::Mixer::step(ron::Controller::step(in,sample.timestamp));
	response={};
	response.timestamp=sample.timestamp;
	response.generation=sample.generation;
	response.trip=result.valid?0:3;
	response.right=result.right;
	response.left=result.left;
	response.radius=.1f; response.track=.26f;
	response.right_sign=in.right_sign; response.left_sign=in.left_sign;
	previous={result.right,result.left};
	return true;
}
int main() {
	hold_cases();
	BalanceInput s{};
	s.tilt=.35f; s.rate_limit=5; s.kp=12; s.kd=2; s.kv=.4f; s.ky=.4f;
	s.limit=2; s.slew=100; s.speed_limit=5; s.right_sign=1; s.left_sign=-1;
	s.dt=.004f; s.active=1;
	for (int i=-40;i<=40;++i) {
		s.lean=i*.01f;
		s.yaw_sp=.6f;
		const auto e=ron::Controller::step(s,123456);
		const auto w=ron::Mixer::step(e);
		auto in=s;
		BalanceOutput reference{};
		assert(w.valid==bool(ron_balance_step(&in,&reference)));
		assert(w.timestamp==123456 && w.right==reference.right && w.left==reference.left);
		assert(ron::bounded_demand(in,w.right,w.left));
		assert(!ron::bounded_demand(in,NAN,0));
		assert(!ron::bounded_demand(in,1,0));
	}
	s.lean=.01f;
	auto effort=ron::Controller::step(s,123456);
	assert(effort.valid);
	effort.turn=NAN;
	assert(!ron::Mixer::step(effort).valid);
	// Real packet parsing, reply matching, virtual CAN and allocation with a synchronous uORB stub.
	ron::HilPipeline pipeline;
	ron::VirtualDrive bus{};
	tuning.kp=14; tuning.kd=3; tuning.kv=2; tuning.ky=.25f;
	tuning.trim=.002f; tuning.tilt=.15f; tuning.rate_limit=2;
	tuning.limit=1; tuning.slew=50; tuning.speed_limit=1;
	tuning.right_sign=1; tuning.left_sign=-1;
	auto run = [&](unsigned seq, int fault) {
		uint32_t data[24]{};
		auto *p=reinterpret_cast<uint8_t *>(data);
		data[1]=seq;
        if (fault == -2) { data[10]=1; }
        if (fault == -3) { data[11]=1; }
		float lean=.01f;
		memcpy(p+8,&lean,4);
		for (int i=0;i<2;i++) {
			auto *slot=p+52+20*i;
			slot[0]=32*i+1;
			slot[6]=8;
			slot[10]=32*i+9;
			if (fault==i) {slot[2]=4;}
		}
		bus.step(p,[&](const uint32_t *input,uint32_t *out) {
			auto geometry=pipeline.dispatch(input,out);
			if (!out[4]) {
				assert(geometry.radius==.1f && geometry.track==.26f);
				assert(geometry.right_sign==tuning.right_sign && geometry.left_sign==tuning.left_sign);
			}
			return geometry;
		});
		if (fault>=0) {assert(data[10+fault] && data[12+fault]==4);}
		if(data[4]) {assert(data[2]==0 && data[3]==0);}
		else if(seq) {assert(data[2] && data[3]);}
		if (seq==1 && !data[4]) {
			auto physical=tuning;
			physical.lean=lean;
			physical.dt=.004f;
			physical.active=1;
			BalanceOutput expected{};
			assert(ron_balance_step(&physical,&expected));
			assert(!memcmp(data+2,&expected,sizeof(expected)));
		}
		return data[4];
	};
	// A missing gain must trip, never substitute the standalone fixture.
	tuning.kp=0;
	assert(run(0,-1));
	tuning.kp=9;
        assert(run(0,-2));
        assert(run(0,-3));
	assert(!run(0,-1) && !run(1,-1));
	tuning.kp=14;
	tuning.right_sign=-1; tuning.left_sign=1;
	assert(!run(0,-1) && !run(1,-1));
	assert(run(3,-1)); // discontinuity
	assert(!run(0,-1));
	++generation;
	assert(run(1,-1)); // generation change needs step zero
	for (int fault : {0,1}) {
		assert(!run(0,-1) && !run(1,-1));
		assert(run(2,fault) && run(3,-1));
	}
	assert(!run(0,-1));
	online=false;
	assert(run(1,-1));
	online=true;
	assert(run(2,-1));
}
CPP
rustc --edition 2024 --cfg ron_hil --crate-type lib --emit obj -C panic=abort -O balance.rs -o "$work/rust.o"
g++ -std=c++17 -Wall -Wextra -Werror -I. -I"$work" -I"$build" "$work/test.cpp" "$work/rust.o" -o "$work/test"
"$work/test"
bash test-wheel-bench.sh "$work/rust.o" -DTEST_DRIVE_BOUNDARY -I"$work" -I"$build"
