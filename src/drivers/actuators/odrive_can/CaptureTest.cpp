#include "BalanceCapture.hpp"
#include <cassert>
#include <cstdio>

struct Manual {
	static constexpr uint8_t SOURCE_MAVLINK_0 = 2;
	uint8_t data_source{2};
	uint32_t source_system_id{1};
	uint8_t source_component_id{191};
	bool valid{true};
	uint64_t timestamp_sample{};
	float pitch{}, roll{}, yaw{}, aux5{}, aux6{};
	uint16_t buttons{};
};

struct Trial {
	ron::BalanceCapture capture{};
	Manual m{};
	uint64_t now{1000000};
	BalanceInput in{};
	float right{}, left{};
	bool allowed{true};
	Trial()
	{
		in.dt = .004f;
		in.active = 1;
		in.tilt = .349f;
		in.speed_limit = 1.f;
		in.rate_limit = 4.f;
		in.limit = .9f;
		in.slew = 1.f;
		in.right_sign = 1;
		in.left_sign = -1;
		in.kp = 3.4f;
		in.kd = .55f;
		in.kv = .22f;
	}
	float tick(bool held, bool fresh = true)
	{
		now += 4000;
		m.aux5 = held ? .731f : 0.f;
		m.aux6 = held ? -.619f : 0.f;
		if (fresh) { m.timestamp_sample = now; }
		in.reaction = 0.f;
		return capture.update(now, 990000, allowed, m, in, right, left);
	}
	void prepare()
	{
		for (unsigned k = 0; k < 150; ++k) { assert(tick(false) == 0.f); }
		assert(capture.phase() == ron::BalanceCapture::Ready);
	}
};

int main(int argc, char **)
{
	using C = ron::BalanceCapture;
	Trial t;
	for (int j = 0; j < 500; ++j) { assert(t.tick(true) == 0.f); }
	t.prepare();
	for (int j = 0; j < 280; ++j) { t.tick(true); }
	assert(t.capture.phase() == C::Fit);
	for (int j = 0; j < 12; ++j) {
		auto lost = t;
		switch (j) {
		case 0: lost.allowed = false; break;
		case 1: lost.m.pitch = .01f; break;
		case 2: lost.in.lean = .05f; break;
		case 3: lost.in.rate = .4f; break;
		case 4: lost.in.right = -.4f; break;
		case 5: lost.left = .21f; break;
		case 6: lost.m.source_component_id = 190; break;
		case 7: lost.m.timestamp_sample -= 120000; break;
		case 8: lost.in.prev_right = -.6f; break;
		case 9: lost.in.dt = .012f; break;
		case 10: lost.m.valid = false; break;
		case 11: break;
		}
		assert(lost.tick(j != 11, j != 7) == 0.f);
		assert(lost.capture.phase() == C::Cancelled);
		assert(lost.tick(true) == 0.f);
	}
	Trial plant;
	plant.prepare();
	auto &in = plant.in;
	BalanceGuard g{};
	BalanceTerms terms{};
	double torque[4010]{};
	double lean{}, rate{}, speed{}, position{}, sums[2]{}, peaks[2]{};
	for (int k = 0; k <= 4000; ++k) {
		in.lean = lean;
		in.rate = rate;
		in.right = speed;
		in.left = -speed;
		plant.right = position;
		plant.left = -position;
		const float u = plant.tick(true, k % 10 == 0);
		const auto phase = plant.capture.phase();
		assert(phase != C::Cancelled);
		assert(fabsf(u) <= .01501f);
		if (phase == C::Fit || phase == C::Check) {
			const unsigned j = phase == C::Fit ? 0 : 1;
			sums[j] += u;
			peaks[j] = fmax(peaks[j], fabs(u));
		} else { assert(u == 0.f); }
		in.reaction = u;
		BalanceOutput out{};
		assert(ron_balance_step(&in, &out));
		assert(!(ron_guard(&in, &g, &terms, 4000, 500, 160) & 12));
		assert(fabsf(out.right - in.prev_right) <= .004001f);
		assert(fabsf(out.right + out.left) < .00001f);
		in.prev_right = out.right;
		in.prev_left = out.left;
		if (argc > 1) {
			printf("%u %u %.9g %.9g %.9g %.9g %.9g %.9g\n", unsigned(phase), plant.capture.elapsed_ms(),
			       double(u), double(out.right), lean, rate, speed, position);
		}
		torque[k + 3] = out.right;
		for (int j = 0; j < 10; ++j) {
			const double accel = 26 * lean - 1.2 * rate - 12 * torque[k];
			const double wheel = -lean - speed + 6 * torque[k];
			lean += .0004 * rate;
			position += .0004 * speed;
			rate += .0004 * accel;
			speed += .0004 * wheel;
		}
	}
	assert(plant.capture.phase() == C::Complete);
	for (int j = 0; j < 2; ++j) {
		assert(fabs(sums[j]) < .0001 && peaks[j] > .01);
	}
	assert(plant.tick(true) == 0.f);
}
