#pragma once
#include <cstdint>

namespace ron
{
// Matches odometry.rs. All storage belongs to a single session.
struct OdomSample {
	uint64_t right_us, left_us, imu_us;
	float right, left, pitch, yaw, radius, track;
	int32_t right_sign, left_sign;
	uint32_t reset, healthy;
};

struct OdomPose {
	uint64_t stamp, origin;
	float x, y, heading, speed, rate, wheel_turn, residual;
	uint32_t valid;
};

struct Odometry {
	OdomSample last{};
	OdomPose pose{};

	template<class Message>
	bool update(uint64_t now, const OdomSample &sample, Message &m);
};

static_assert(sizeof(OdomSample) == 64 && sizeof(OdomPose) == 48 && sizeof(Odometry) == 112);
extern "C" uint32_t ron_odom_update(Odometry *, uint64_t, const OdomSample *);

template<class Message>
bool Odometry::update(uint64_t now, const OdomSample &sample, Message &m)
{
	if (!ron_odom_update(this, now, &sample)) { return false; }

	m.timestamp = now;
	m.timestamp_sample = pose.stamp;
	m.segment_start = pose.origin;
	m.x_m = pose.x;
	m.y_m = pose.y;
	m.yaw_rad = pose.heading;
	m.speed_m_s = pose.speed;
	m.yaw_rate_rad_s = pose.rate;
	m.wheel_yaw_delta_rad = pose.wheel_turn;
	m.yaw_residual_rad = pose.residual;
	m.valid = pose.valid != 0;
	return true;
}
}
