#pragma once
#include "ControlSample.hpp"
#include "VirtualDrive.hpp"
#include "Session.hpp"
#include "CANSimple.hpp"
#include <poll.h>
#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/ron_control_sample.h>
#include <uORB/topics/ron_sim_reply.h>

namespace ron
{
// Only the MAVLink receiver thread waits here. The CAN work queue never
// waits on serial or the simulator. Never forward a packet to physical CAN.
class HilPipeline
{
public:
	~HilPipeline()
	{
		if (_reply >= 0) { orb_unsubscribe(_reply); }
	}

	WheelGeometry dispatch(const uint32_t *input, uint32_t *output)
	{
		ron_control_sample_s sample{};
		sample.generation = ron_sim_generation();
		sample.sequence = input[1];
		if (!sample.sequence) {
			_generation = sample.generation;
			_sequence = 0;
			_trip = 0;
		}

		ron_sim_reply_s result{};
		if (!_trip) {
			if (!sample.generation || sample.generation != _generation || sample.sequence != _sequence
			    || memcmp(input, "RHI1", 4) != 0) {
				_trip = 1;
			} else if (input[12]) {
				_trip = 2;
			} else {
				float fields[10];
				memcpy(fields, input + 2, sizeof(fields));
				sample.lean = fields[0];
				sample.rate = fields[1];
				sample.roll = fields[2];
				sample.roll_rate = fields[3];
				sample.yaw_rate = fields[4];
				sample.right = fields[5];
				sample.left = fields[6];
				sample.cg = fields[7];
				sample.speed_sp = fields[8];
				sample.yaw_sp = fields[9];
				_trip = exchange(sample, result) ? result.trip : 3;
			}
		}
		++_sequence;
		memcpy(output, "RHO1", 4);
		output[1] = sample.sequence;
		const auto right = odrive_can::set_input_torque(0, _trip ? 0.f : result.right);
		const auto left = odrive_can::set_input_torque(1, _trip ? 0.f : result.left);
		memcpy(output + 2, right.data, sizeof(float));
		memcpy(output + 3, left.data, sizeof(float));
		output[4] = _trip;
		output[5] = result.warnings;
		memcpy(output + 6, result.terms, 4 * sizeof(float));
		return {result.radius, result.track, result.right_sign, result.left_sign};
	}

private:
	bool exchange(ron_control_sample_s &sample, ron_sim_reply_s &result)
	{
		if (_reply < 0) {
			_reply = orb_subscribe(ORB_ID(ron_sim_reply));
			if (_reply < 0) { return false; }
		}

		sample.timestamp = hrt_absolute_time();
		if (!_sample.publish(sample)) { return false; }

		// A retained publication may precede the first fresh reply.
		for (unsigned attempt = 0; attempt < 2; ++attempt) {
			pollfd fd{_reply, POLLIN, 0};
			ron_sim_reply_s demand{};

			if (poll(&fd, 1, 3) != 1 || !(fd.revents & POLLIN)
			    || orb_copy(ORB_ID(ron_sim_reply), _reply, &demand) != 0
			    || sample.generation != ron_sim_generation()
			    || !fresh(hrt_absolute_time(), sample.timestamp, 3999)) { return false; }

			if (demand.timestamp < sample.timestamp) { continue; }
			if (demand.timestamp != sample.timestamp || demand.generation != sample.generation) { return false; }
			result = demand;
			return true;
		}

		return false;
	}

	uint32_t _sequence{}, _trip{};
	uint32_t _generation{};
	int _reply{-1};
	uORB::Publication<ron_control_sample_s> _sample{ORB_ID(ron_control_sample)};
};
}
