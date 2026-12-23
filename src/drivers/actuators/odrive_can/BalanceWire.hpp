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

constexpr unsigned WheelsLength = 28;

// Right then left, unwrapped radians and radians/sec, positive forward.
template<class Wheels>
void encode_wheels(const Wheels &w, uint8_t *p)
{
	memcpy(p, "RWH1", 4);
	memcpy(p + 4, &w.timestamp, 8);
	memcpy(p + 12, w.wheel_angle, 8);
	memcpy(p + 20, w.wheel_speed, 8);
}

inline bool addressed(bool telem1, unsigned system, unsigned component, unsigned source_system,
		      unsigned source_component, unsigned target_system, unsigned target_component)
{
	return telem1 && system != 0 && component != 0 && system == source_system && system == target_system
	       && component == target_component && source_component == Companion && source_component != component;
}

template<class Sample>
bool decode(const uint8_t *p, unsigned length, Sample &s)
{
	const bool extended = length == 44 && memcmp(p, "RCG2", 4) == 0;

	if (!extended && (length != 20 || memcmp(p, "RCG1", 4) != 0)) {
		return false;
	}

	memcpy(&s.echo, p + 4, 8);
	memcpy(&s.forward, p + 12, 4);
	memcpy(&s.height, p + 16, 4);
	s.cg_velocity = s.reaction = s.payload_kg = s.speed = s.yaw = 0.f;
	s.confidence = 1.f;

	if (extended) {
		memcpy(&s.cg_velocity, p + 20, 4);
		memcpy(&s.reaction, p + 24, 4);
		memcpy(&s.payload_kg, p + 28, 4);
		memcpy(&s.confidence, p + 32, 4);
		memcpy(&s.speed, p + 36, 4);
		memcpy(&s.yaw, p + 40, 4);
	}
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
constexpr unsigned TraceLength = 124;
template<class T>
void encode_trace(const T &s, uint8_t *p)
{
	memcpy(p, "RBT1", 4);
	memcpy(p + 4, &s.timestamp, 8);
	const uint32_t words[] = {s.interval_us, s.work_us, s.peak_work_us, s.late_ticks, s.attitude_age_us,
				  s.rate_age_us, s.inhibits, s.saturation_ms};
	const float values[] = {s.lean, s.roll, s.pitch_rate, s.right_speed, s.left_speed, s.proportional,
				s.derivative, s.velocity, s.turn, s.reaction, s.right_request, s.left_request,
				s.right_sent, s.left_sent, s.speed_sp, s.yaw_sp, s.payload_kg, s.confidence, s.cg_velocity};
	static_assert(12 + sizeof(words) + sizeof(values) + 4 == TraceLength, "trace payload");
	memcpy(p + 12, words, sizeof(words));
	memcpy(p + 44, values, sizeof(values));
	p[120] = s.phase;
	p[121] = s.warnings;
	p[122] = s.fault;
	p[123] = s.valid;
}

constexpr unsigned DriveLength = 120;

template<class Status>
void encode_drive(const Status &s, unsigned i, uint8_t *p)
{
	memcpy(p, "ROD1", 4);
	memcpy(p + 4, &s.timestamp, 8);
	memcpy(p + 12, &s.clear_echo, 8);
	memcpy(p + 20, &s.fault_time, 8);
	memcpy(p + 28, &s.last_error_time[i], 8);
	memcpy(p + 36, &s.motor[i], 8);
	memcpy(p + 44, &s.last_motor[i], 8);
	const uint32_t words[] = {s.axis_error[i], s.encoder[i], s.controller[i], s.last_axis[i],
				  s.last_encoder[i], s.last_controller[i], s.errors[i], s.rx_frames,
				  s.tx_frames, s.rx_errors, s.tx_errors};
	memcpy(p + 52, words, sizeof(words));
	memcpy(p + 96, &s.voltage[i], 4);
	memcpy(p + 100, &s.current[i], 4);
	memcpy(p + 104, &s.heartbeat_ms[i], 2);
	memcpy(p + 106, &s.encoder_ms[i], 2);
	memcpy(p + 108, &s.bus_ms[i], 2);
	p[110] = i;
	p[111] = s.node[0];
	p[112] = s.node[1];
	p[113] = s.state[i];
	p[114] = s.flags[i] | (s.last_flags[i] << 4);
	p[115] = s.valid[i];
	p[116] = s.clear_result;
	p[117] = s.last_fault;
	p[118] = s.fault;
	p[119] = s.driver_state | (s.clear_ready << 7);
}

template<class Request>
bool decode_clear(const uint8_t *p, unsigned length, Request &r)
{
	if (length != 14 || memcmp(p, "RCL1", 4) != 0) { return false; }

	memcpy(&r.echo, p + 4, 8);
	r.right = p[12];
	r.left = p[13];
	return r.echo && r.right < 63 && r.left < 63 && r.left != r.right;
}
} // namespace ron
