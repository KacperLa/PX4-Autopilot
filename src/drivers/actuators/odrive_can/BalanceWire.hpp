#pragma once

#include <cstdint>
#include <cstring>

// Standard MAVLink 2 TUNNEL, unknown payload type, versioned by the first
// four bytes. The STM32 and Linux test host both use little-endian IEEE754.
namespace ron
{
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && sizeof(float) == 4, "wire byte order");
constexpr uint8_t Companion = 191;
constexpr unsigned StatusLength = 72;

inline bool addressed(bool telem1, unsigned system, unsigned component, unsigned source_system,
		      unsigned source_component, unsigned target_system, unsigned target_component)
{
	return telem1 && system != 0 && component != 0 && system == source_system && system == target_system
	       && component == target_component && source_component == Companion && source_component != component;
}

template<class Sample>
bool decode(const uint8_t *p, unsigned length, Sample &s)
{
	if (length != 20 || memcmp(p, "RCG1", 4) != 0) {
		return false;
	}

	memcpy(&s.echo, p + 4, 8);
	memcpy(&s.forward, p + 12, 4);
	memcpy(&s.height, p + 16, 4);
	return true;
}

template<class Status>
void encode(const Status &s, uint8_t *p)
{
	memcpy(p, "RBS1", 4);
	memcpy(p + 4, &s.timestamp, 8);
	memcpy(p + 12, &s.accepted_echo, 8);
	memcpy(p + 20, &s.interval_us, 4);
	memcpy(p + 24, &s.rejected, 4);
	p[28] = s.state;
	p[29] = s.fault;
	p[30] = s.cg_mode;
	p[31] = s.flags;
	const float fields[] = {s.lean, s.roll, s.pitch_rate, s.yaw_rate, s.right_velocity, s.left_velocity,
				s.right_torque, s.left_torque, s.cg_target, s.cg_applied};
	static_assert(sizeof(fields) + 32 == StatusLength, "status payload size");
	memcpy(p + 32, fields, sizeof(fields));
}
} // namespace ron
