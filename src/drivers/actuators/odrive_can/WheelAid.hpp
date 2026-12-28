#pragma once
#include "BalanceGate.hpp"
#include <cmath>
namespace ron
{
// Planar no-slip axle velocity in body FRD. Do not feed EKF-derived
// orientation or integrated world position back as independent observations.
struct WheelAid {
	uint64_t segment{}, sent{};
	uint8_t resets{};

	template<class Odom, class Message>
	bool sample(uint64_t now, const Odom &o, float pitch, float roll, Message &m)
	{
		constexpr uint64_t interval = 20000; // at most 50 Hz
		if (!o.valid || !o.segment_start || !fresh(now, o.timestamp_sample, 30000)
		    || !(fabsf(o.speed_m_s) <= 3.f)
		    || !(fabsf(o.yaw_residual_rad) < 0.03f)
		    || !(fabsf(pitch) < 0.35f && fabsf(roll) < 0.2f)) {
			segment = 0;
			return false;
		}

		if (o.timestamp_sample <= sent || o.timestamp_sample - sent < interval) { return false; }
		if (segment != o.segment_start || o.timestamp_sample - sent > 100000) {
			if (sent) { ++resets; }
			segment = o.segment_start;
		}

		sent = o.timestamp_sample;
		m.timestamp = now;
		m.timestamp_sample = sent;
		m.reset_counter = resets;
		m.quality = 100;
		m.pose_frame = Message::POSE_FRAME_UNKNOWN;
		m.velocity_frame = Message::VELOCITY_FRAME_BODY_FRD;

		for (auto &v : m.q) { v = NAN; }
		for (unsigned i = 0; i < 3; ++i) {
			m.position[i] = m.position_variance[i] = NAN;
			m.angular_velocity[i] = m.orientation_variance[i] = NAN;
		}

		// Rotate horizontal forward motion into the pitching body frame.
		const float vertical = o.speed_m_s * sinf(pitch);
		m.velocity[0] = o.speed_m_s * cosf(pitch);
		m.velocity[1] = vertical * sinf(roll);
		m.velocity[2] = vertical * cosf(roll);
		// Nominal 0.10 m/s longitudinal uncertainty. Cross-axis observations
		// are planar constraints, with substantially less weight.
		m.velocity_variance[0] = 0.01f;
		m.velocity_variance[1] = m.velocity_variance[2] = 1.f;
		return true;
	}
};
}
