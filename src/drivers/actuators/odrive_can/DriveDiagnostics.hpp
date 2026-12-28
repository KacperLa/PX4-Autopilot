#pragma once
#include "CANSimple.hpp"
#include "BalanceGate.hpp"

namespace ron
{
inline uint16_t age_ms(uint64_t now, uint64_t stamp)
{
	return fresh(now, stamp, 65534999) ? static_cast<uint16_t>((now - stamp) / 1000) : UINT16_MAX;
}

inline uint8_t error_flags(const odrive_can::Heartbeat &h)
{
	return (h.motor_flags ? 1 : 0) | (h.encoder_flags ? 2 : 0) | ((h.controller_flags & 127) ? 4 : 0);
}

struct DriveDetail {
	uint64_t stamp[3]{};
	uint64_t value[3]{};
	uint64_t last[3]{};
	uint64_t last_time{};
	uint32_t last_axis{};
	uint32_t count{};
	uint8_t last_flags{};
	bool incident{};
	bool trip{};
	bool other_fault{};

	void heartbeat(uint64_t now, const odrive_can::Heartbeat &h)
	{
		const uint8_t flags = error_flags(h);

		if (h.healthy()) {
			incident = false;
			return;
		}

		trip = true;
		other_fault |= flags != 0 || h.axis_error != 0x800u;

		if (!incident || last_axis != h.axis_error || last_flags != flags) {
			++count;
			last_time = now;
			last_axis = h.axis_error;
			last_flags = flags;
			incident = true;

			for (unsigned i = 0; i < 3; ++i) {
				last[i] = 0;
				stamp[i] = 0;
				value[i] = 0;
			}
		}
	}

	bool receive(uint64_t now, const odrive_can::Frame &f)
	{
		if (f.length != 8 || f.remote_request) { return false; }

		using odrive_can::Command;
		unsigned index;

		switch (odrive_can::command(f.id)) {
		case Command::GetMotorError: index = 0; break;
		case Command::GetEncoderError: index = 1; break;
		case Command::GetControllerError: index = 2; break;
		default: return false;
		}

		stamp[index] = now;
		value[index] = index == 0 ? odrive_can::get_le<uint64_t>(f.data) : odrive_can::get_le<uint32_t>(f.data);

		if (incident) { last[index] |= value[index]; }

		return true;
	}
};

struct ClearGuard {
	uint64_t echo{};
	uint64_t sent{};
	uint8_t result{}; // 1 sent, 2 healthy after send, 3 refused, 4 write failure, 5 unconfirmed

	template<class Request>
	bool accept(const Request &r, uint64_t now, uint64_t issued, bool ready, uint8_t right, uint8_t left)
	{
		if (result == 1 || !r.echo || r.echo != issued || r.echo <= echo) { return false; }

		echo = r.echo;
		result = 3;

		if (!ready || !fresh(now, issued, 400000) || r.timestamp < issued
		    || r.timestamp > now || r.right != right || r.left != left || right >= 63 || left >= 63
		    || right == left || (sent && (now < sent || now - sent < 5000000))) {
			return false;
		}

		result = 1;
		sent = now;
		return true;
	}

	void confirm(uint64_t now, bool ready, bool healthy, uint64_t right, uint64_t left)
	{
		if (result != 1) { return; }

		if (!ready || !fresh(now, sent, 1500000)) {
			result = 5;

		} else if (right > sent && left > sent && healthy) {
			result = 2;
		}
	}
};
} // namespace ron
