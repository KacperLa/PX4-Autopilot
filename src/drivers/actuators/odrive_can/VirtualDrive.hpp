#pragma once
#include "DriveDiagnostics.hpp"

// Simulation only. No descriptors, uORB publishers, arming or bus access.
// RVC1 = sample + four fixed CANSimple slots (11-bit LE id, eight bytes).
// RVO1 = controller reply + first cause and raw axis error per side.
extern "C" void ron_hil_step(uint32_t *, const uint32_t *, uint32_t *);
extern "C" uint32_t ron_advisory(uint32_t *, const uint32_t *, const uint32_t *, float, float, int32_t, int32_t);
namespace ron
{
struct WheelGeometry {
	float radius, track;
	int32_t right_sign, left_sign;
};

struct VirtualDrive {
	struct Wheel {
		odrive_can::Heartbeat heartbeat{};
		odrive_can::EncoderEstimates encoder{};
		DriveDetail detail{};
		uint64_t heartbeat_timestamp{}, encoder_timestamp{};
	};
	Wheel wheels[2]{};
	uint32_t dwell[3]{};
	uint32_t cause[2]{};
	uint32_t error[2]{};

	void step(uint32_t *state, uint8_t *packet)
	{
		// Local regression fixture only.
		step(packet, [state](const uint32_t *input, uint32_t *output) {
			ron_hil_step(state, input, output);
			return WheelGeometry{.0885f, .235f, 1, -1};
		});
	}

	template<typename Dispatch>
	void step(uint8_t *packet, Dispatch dispatch)
	{
		using namespace odrive_can;
		uint32_t input[13], output[10];
		memcpy(input, packet, sizeof(input));
		memcpy(input, "RHI1", 4);
		if (input[1] == 0) { *this = {}; }
		// The virtual bus uses plant time. Link loss is independently guarded by SimulationEpoch.
		const uint64_t now = 1 + uint64_t(input[1]) * 4000;
		for (unsigned i = 0; i < 2; ++i) {
			auto &w = wheels[i];
			uint32_t reason = 0;
			for (unsigned j = 0; j < 2; ++j) {
				const auto *slot = packet + 52 + 20 * i + 10 * j;
				const uint16_t id = get_le<uint16_t>(slot);
				if (id == UINT16_MAX) { continue; }
				const auto expected = j ? Command::GetEncoderEstimates : Command::Heartbeat;
				if (id != make_id(i, expected)) {
					reason |= 16;
					continue;
				}
				Frame f{id, 8, {}};
				memcpy(f.data, slot + 2, 8);
				const auto motion = receive_motion(w, f, now);
				if (motion == MotionFrame::Heartbeat) { w.detail.heartbeat(now, w.heartbeat); }
				if (motion == MotionFrame::Invalid) { reason |= 16; }
			}
			if (w.detail.trip) { reason |= 1; }
			if (!fresh(now, w.heartbeat_timestamp, 300000)) { reason |= 2; }
			if (!feedback_valid(now, now, now, w.encoder_timestamp, w.encoder_timestamp, 4000)) { reason |= 4; }
			if (w.heartbeat.axis_state != uint8_t(AxisState::ClosedLoopControl)) { reason |= 8; }
			if (!std::isfinite(w.encoder.velocity_turns_s) || !std::isfinite(w.encoder.position_turns)) { reason |= 16; }
			if (reason && !cause[i]) {
				cause[i] = reason;
				error[i] = w.heartbeat.axis_error;
			}
			memcpy(&input[7 + i], &w.encoder.velocity_turns_s, sizeof(float));
		}
		if (cause[0] || cause[1]) { input[12] = 1; }
		const auto geometry = dispatch(input, output);
		output[5] |= ron_advisory(dwell, input, output, geometry.radius, geometry.track,
					  geometry.right_sign, geometry.left_sign);
		memcpy(packet, output, sizeof(output));
		memcpy(packet, "RVO1", 4);
		memcpy(packet + 40, cause, sizeof(cause));
		memcpy(packet + 48, error, sizeof(error));
	}
};
}
