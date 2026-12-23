#pragma once
#include <cstdint>
namespace ron {
	enum class DriverState : uint8_t {
		Disarmed,
		WaitingForClosedLoop,
		Active,
		FaultLatched,
	};

}
