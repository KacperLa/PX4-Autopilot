/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include <cstddef>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace odrive_can
{

// ODrive CANSimple as implemented by legacy firmware 0.5.6. ODrive hardware
// version and firmware version are independent; v3.6 boards must run a
// compatible 0.5.x firmware for this message layout.
enum class Command : uint8_t {
	Heartbeat = 0x01,
	Estop = 0x02,
	GetMotorError = 0x03,
	GetEncoderError = 0x04,
	GetSensorlessError = 0x05,
	SetAxisNodeId = 0x06,
	SetAxisRequestedState = 0x07,
	GetEncoderEstimates = 0x09,
	GetEncoderCount = 0x0a,
	SetControllerModes = 0x0b,
	SetInputPosition = 0x0c,
	SetInputVelocity = 0x0d,
	SetInputTorque = 0x0e,
	SetLimits = 0x0f,
	GetIq = 0x14,
	ResetOdrive = 0x16,
	GetBusVoltageCurrent = 0x17,
	ClearErrors = 0x18,
	GetControllerError = 0x1d,
};

enum class AxisState : uint8_t {
	Idle = 1,
	ClosedLoopControl = 8,
};

enum class ControlMode : int32_t {
	Torque = 1,
	Velocity = 2,
	Position = 3,
};

enum class InputMode : int32_t {
	Passthrough = 1,
};

struct Frame {
	uint16_t id{0};
	uint8_t length{0};
	uint8_t data[8]{};
	bool remote_request{false};
};

struct Heartbeat {
	uint32_t axis_error{0};
	uint8_t axis_state{0};
	uint8_t motor_flags{0};
	uint8_t encoder_flags{0};
	uint8_t controller_flags{0};

	bool healthy() const
	{
		// Bit 7 of controller_flags is trajectory_done, not an error.
		return axis_error == 0 && motor_flags == 0 && encoder_flags == 0 && (controller_flags & 0x7f) == 0;
	}
};

struct EncoderEstimates {
	float position_turns{0.f};
	float velocity_turns_s{0.f};
};

struct BusVoltageCurrent {
	float voltage_v{0.f};
	float current_a{NAN};
};

static constexpr uint16_t make_id(uint8_t node_id, Command command)
{
	return static_cast<uint16_t>((static_cast<uint16_t>(node_id) << 5) | static_cast<uint8_t>(command));
}

static constexpr uint8_t node_id(uint16_t id) { return static_cast<uint8_t>((id >> 5) & 0x3f); }
static constexpr Command command(uint16_t id) { return static_cast<Command>(id & 0x1f); }

template<typename T>
inline void put_le(uint8_t *destination, T value)
{
	static_assert(sizeof(T) <= 8, "CANSimple value is too large");
	memcpy(destination, &value, sizeof(T));
}

template<typename T>
inline T get_le(const uint8_t *source)
{
	static_assert(sizeof(T) <= 8, "CANSimple value is too large");
	T value{};
	memcpy(&value, source, sizeof(T));
	return value;
}

inline Frame set_axis_state(uint8_t node, AxisState state)
{
	Frame frame{make_id(node, Command::SetAxisRequestedState), 4, {}};
	put_le<uint32_t>(frame.data, static_cast<uint32_t>(state));
	return frame;
}

inline Frame set_controller_mode(uint8_t node, ControlMode control_mode)
{
	Frame frame{make_id(node, Command::SetControllerModes), 8, {}};
	put_le<int32_t>(&frame.data[0], static_cast<int32_t>(control_mode));
	put_le<int32_t>(&frame.data[4], static_cast<int32_t>(InputMode::Passthrough));
	return frame;
}

inline Frame set_input_velocity(uint8_t node, float velocity_turns_s, float torque_feedforward_nm = 0.f)
{
	Frame frame{make_id(node, Command::SetInputVelocity), 8, {}};
	put_le<float>(&frame.data[0], velocity_turns_s);
	put_le<float>(&frame.data[4], torque_feedforward_nm);
	return frame;
}

inline Frame set_input_position(uint8_t node, float position_turns, float velocity_feedforward_turns_s = 0.f,
				float torque_feedforward_nm = 0.f)
{
	Frame frame{make_id(node, Command::SetInputPosition), 8, {}};
	put_le<float>(&frame.data[0], position_turns);
	// Legacy CANSimple packs the two feed-forward values as signed int16 with
	// a scale of 1e-3, rather than as full-width floats.
	const auto velocity = static_cast<int16_t>(velocity_feedforward_turns_s * 1000.f);
	const auto torque = static_cast<int16_t>(torque_feedforward_nm * 1000.f);
	put_le<int16_t>(&frame.data[4], velocity);
	put_le<int16_t>(&frame.data[6], torque);
	return frame;
}

inline Frame set_input_torque(uint8_t node, float torque_nm)
{
	Frame frame{make_id(node, Command::SetInputTorque), 4, {}};
	put_le<float>(&frame.data[0], torque_nm);
	return frame;
}

inline bool parse_heartbeat(const Frame &frame, Heartbeat &heartbeat)
{
	if (command(frame.id) != Command::Heartbeat || frame.length != 8) {
		return false;
	}

	heartbeat.axis_error = get_le<uint32_t>(&frame.data[0]);
	heartbeat.axis_state = frame.data[4];
	heartbeat.motor_flags = frame.data[5];
	heartbeat.encoder_flags = frame.data[6];
	heartbeat.controller_flags = frame.data[7];
	return true;
}

inline bool parse_encoder_estimates(const Frame &frame, EncoderEstimates &estimates)
{
	if (command(frame.id) != Command::GetEncoderEstimates || frame.length != 8) {
		return false;
	}

	estimates.position_turns = get_le<float>(&frame.data[0]);
	estimates.velocity_turns_s = get_le<float>(&frame.data[4]);
	return true;
}

inline Frame get_bus_voltage_current(uint8_t node)
{
	// Legacy 0.5.x firmware names this Get_Vbus_Voltage and expects an RTR
	// with DLC 4. Newer firmware replies with an additional current float.
	Frame frame{make_id(node, Command::GetBusVoltageCurrent), 4, {}};
	frame.remote_request = true;
	return frame;
}

inline bool parse_bus_voltage_current(const Frame &frame, BusVoltageCurrent &value)
{
	if (command(frame.id) != Command::GetBusVoltageCurrent || (frame.length != 4 && frame.length != 8)) {
		return false;
	}

	value.voltage_v = get_le<float>(&frame.data[0]);
	value.current_a = frame.length == 8 ? get_le<float>(&frame.data[4]) : NAN;
	return true;
}

// Shared by the NuttX and in-memory transports. A corrupted sample
// invalidates the last velocity immediately, even under fast-math.
enum class MotionFrame { Other, Heartbeat, Encoder, Invalid };

template<class Axis>
MotionFrame receive_motion(Axis &axis, const Frame &frame, uint64_t now)
{
	if (frame.remote_request || frame.id > 0x7ff) { return MotionFrame::Other; }

	if (parse_heartbeat(frame, axis.heartbeat)) {
		axis.heartbeat_timestamp = now;
		return MotionFrame::Heartbeat;
	}

	if (!parse_encoder_estimates(frame, axis.encoder)) { return MotionFrame::Other; }

	for (unsigned offset = 0; offset <= 4; offset += 4) {
		if ((get_le<uint32_t>(frame.data + offset) & 0x7f800000U) == 0x7f800000U) {
			axis.encoder = {};
			axis.encoder_timestamp = 0;
			return MotionFrame::Invalid;
		}
	}

	axis.encoder_timestamp = now;
	return MotionFrame::Encoder;
}

} // namespace odrive_can
