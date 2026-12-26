// Deterministic model of two axes sharing a telemetry burst. The busy
// interval and wake-up jitter are fault injections, not measured wire times.
#include "DriveLink.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	using Link = ron::DriveLink;
	// Exercise actual late frames at each boundary and the first microsecond beyond it.
	for (unsigned idle = 0; idle < 2; ++idle) {
		const uint64_t start = 1000000, limit = idle ? 120000 : 80000;
		const uint64_t delays[] = {80000, 80001, 100000, 120000, 120001};
		for (auto delay : delays) {
			Link l;
			assert(l.step(start, start, start-3000, idle, idle, true, idle) == Link::Action::Query);
			const auto retry = l.step(start+44000, start, start+44000, idle, idle, true, idle);
			assert(retry == (idle ? Link::Action::Query : Link::Action::Wait));
			assert(l.requested == start);
			const auto t = start + delay;
			l.reply(t);
			assert(l.confirmed(t) == (delay <= limit));
			if (delay > limit) {
				assert(l.step(t,t,t,idle,idle,true,idle) == Link::Action::Isolate);
			}
		}
	}
	Link pending;
	pending.replies = 1;
	assert(pending.step(1000000,1000000,997000,true,true,true,true) == Link::Action::Query);
	assert(pending.motion_ready(1079000));
	pending.reply(1080001);
	assert(!pending.motion_ready(1080001));
	assert(pending.step(1080001,1080001,1080001,true,true,true,true) == Link::Action::Isolate);
	unsigned total = 0, dropped = 0, trips = 0;

	for (unsigned offset = 0; offset < 10000; offset += 100) {
		uint32_t rng = offset + 1;
		Link links[2]{};
		uint64_t encoder = 0, last_tx = 0;

		for (unsigned tick = 0; tick < 2500; ++tick) {
			rng = 1664525u * rng + 1013904223u;
			const auto jitter = (rng >> 12) % (rng % 23 == 0 ? 2300 : 65);
			const uint64_t now = 1000000ULL + 4000 * tick + jitter;
			const auto phase = (now + offset) % 10000;

			// PX4 timestamps frames when the work item drains them.
			if (!encoder || (encoder + offset) / 10000 < (now + offset) / 10000) {
				encoder = now;
			}

			for (unsigned i = 0; i < 2; ++i) {
				auto &link = links[i];
				const auto action = link.step(now, encoder, encoder, true, true, links[1 - i].spaced(now), true);
				if (action == Link::Action::Isolate) {
					link.isolated = true;
					++trips;
				}
				if (action != Link::Action::Query) { continue; }
				assert(now - last_tx >= 12000);
				last_tx = now;
				++total;
				if (phase <= 400 || phase >= 9900) {
					++dropped;
					continue;
				}
				link.reply(now + 1000);
			}
		}

		for (auto &link : links) {
			if (!link.isolated) { assert(link.replies >= 90); }
		}
	}

	std::printf("Simulated diagnostic polls %u, injected drops %u, isolations %u\n", total, dropped, trips);
	assert(total >= 18000 && dropped > 0 && dropped < total / 100 && trips == 0);
}
