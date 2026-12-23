#pragma once
#include "CANSimple.hpp"

namespace ron
{
// The only frames permitted in an explicit diagnostic query session.
// A data frame with the same ID must never pass this gate.
inline bool diagnostic_request(const odrive_can::Frame &f, uint8_t right, uint8_t left)
{
	using namespace odrive_can;
	const auto node = node_id(f.id);

	if (!f.remote_request || f.id > 0x7ff || right >= 63 || left >= 63 || right == left
	    || (node != right && node != left)) {
		return false;
	}

	switch (command(f.id)) {
	case Command::GetMotorError:
	case Command::GetEncoderError:
	case Command::GetControllerError:
		return f.length == 8;
	case Command::GetBusVoltageCurrent:
		return f.length == 4;
	default:
		return false;
	}
}
}
