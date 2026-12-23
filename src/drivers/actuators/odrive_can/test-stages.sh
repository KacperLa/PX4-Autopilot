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
cat > "$work/test.cpp" <<'CPP'
#include "ControlStages.hpp"
#include "VirtualDrive.hpp"
extern "C" void ron_hil_dispatch(uint32_t *, const uint32_t *, uint32_t *, void *, int32_t (*)(void *,const BalanceInput *, BalanceOutput *));
#include <cassert>
#include <initializer_list>
int main() {
	ron_control_sample_s s{};
	s.timestamp=123456;
	s.tilt=.35f; s.rate_limit=5; s.kp=12; s.kd=2; s.kv=.4f; s.ky=.4f;
	s.limit=2; s.slew=100; s.speed_limit=5; s.right_sign=1; s.left_sign=-1;
	s.dt=.004f; s.active=1;
	for (int i=-40;i<=40;++i) {
		s.lean=i*.01f;
		s.yaw_sp=.6f;
		const auto e=ron::Controller::step(s);
		const auto w=ron::Mixer::step(e);
		BalanceInput in{};
		ron::copy_sample(in,s);
		BalanceOutput reference{};
		assert(w.valid==bool(ron_balance_step(&in,&reference)));
		assert(w.timestamp==s.timestamp && w.right==reference.right && w.left==reference.left);
		assert(ron::bounded_demand(in,w.right,w.left));
		assert(!ron::bounded_demand(in,NAN,0));
		assert(!ron::bounded_demand(in,1,0));
	}
	s.lean=.01f;
	auto effort=ron::Controller::step(s);
	assert(effort.valid);
	effort.turn=NAN;
	assert(!ron::Mixer::step(effort).valid);
	// Test the complete virtual bus packet through the same Rust dispatch ABI.
	uint32_t state[17]{};
	ron::VirtualDrive bus{};
	bool online=true;
	auto run = [&](unsigned seq, int fault) {
		uint32_t data[24]{};
		auto *p=reinterpret_cast<uint8_t *>(data);
		data[1]=seq;
		float lean=.01f;
		memcpy(p+8,&lean,4);
		for (int i=0;i<2;i++) {
			auto *slot=p+52+20*i;
			slot[0]=32*i+1;
			slot[6]=8;
			slot[10]=32*i+9;
			if (fault==i) {slot[2]=4;}
		}
		bus.step(state,p,[&](uint32_t *st,const uint32_t *input,uint32_t *out) {
			ron_hil_dispatch(st,input,out,&online,[](void *ctx,const BalanceInput *in,BalanceOutput *output)->int32_t {
				if (!*static_cast<bool *>(ctx)) {return 0;}
				ron_control_sample_s msg{};
				ron::copy_sample(msg,*in);
				auto result=ron::Mixer::step(ron::Controller::step(msg));
				*output={result.right,result.left};
				return result.valid;
			});
		});
		if (fault>=0) {assert(data[10+fault] && data[12+fault]==4);}
		if(data[4]) {assert(data[2]==0 && data[3]==0);}
		else if(seq) {assert(data[2] && data[3]);}
		return data[4];
	};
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
