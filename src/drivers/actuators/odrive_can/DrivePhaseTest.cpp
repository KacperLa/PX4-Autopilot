// Deterministic model of two axes sharing a telemetry burst. The busy
// interval and wake-up jitter are fault injections, not measured wire times.
#include "DriveLink.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	using Link = ron::DriveLink;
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
