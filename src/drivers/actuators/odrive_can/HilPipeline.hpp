#pragma once
#include "ControlSample.hpp"
#include "Session.hpp"
#include "CANSimple.hpp"
#include <poll.h>
#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/ron_control_sample.h>
#include <uORB/topics/ron_wheel_demand.h>

extern "C" void ron_hil_dispatch(uint32_t *, const uint32_t *, uint32_t *, void *,
				int32_t (*)(void *, const BalanceInput *, BalanceOutput *));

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

	void dispatch(uint32_t *state, const uint32_t *input, uint32_t *output)
	{
		ron_hil_dispatch(state, input, output, this, step);
	}

private:
	static int32_t step(void *context, const BalanceInput *in, BalanceOutput *out)
	{
		return static_cast<HilPipeline *>(context)->exchange(*in, *out);
	}

	bool exchange(const BalanceInput &in, BalanceOutput &out)
	{
		out = {};
		const auto generation = ron_sim_generation();
		if (!generation) { return false; }

		if (_reply < 0) {
			_reply = orb_subscribe(ORB_ID(ron_wheel_demand));
			if (_reply < 0) { return false; }
		}

		ron_control_sample_s sample{};
		copy_sample(sample, in);
		sample.timestamp = hrt_absolute_time();
		if (!_sample.publish(sample)) { return false; }

		// A retained publication may precede the first fresh reply.
		for (unsigned attempt = 0; attempt < 2; ++attempt) {
			pollfd fd{_reply, POLLIN, 0};
			ron_wheel_demand_s demand{};

			if (poll(&fd, 1, 3) != 1 || !(fd.revents & POLLIN)
			    || orb_copy(ORB_ID(ron_wheel_demand), _reply, &demand) != 0
			    || generation != ron_sim_generation()
			    || !fresh(hrt_absolute_time(), sample.timestamp, 3999)) { return false; }

			if (demand.timestamp < sample.timestamp) { continue; }
			if (demand.timestamp != sample.timestamp || !demand.valid
			    || !bounded_demand(in, demand.right, demand.left)) { return false; }

			// Model the exact CANSimple torque bytes the drives would receive.
			const auto right = odrive_can::set_input_torque(0, demand.right);
			const auto left = odrive_can::set_input_torque(1, demand.left);
			out.right = odrive_can::get_le<float>(right.data);
			out.left = odrive_can::get_le<float>(left.data);
			return true;
		}

		return false;
	}

	int _reply{-1};
	uORB::Publication<ron_control_sample_s> _sample{ORB_ID(ron_control_sample)};
};
}
