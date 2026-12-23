#pragma once
#include "BalanceGate.hpp"
#include <cstring>

namespace ron
{
enum class Session : uint8_t { Off, Sim, Shadow, Hardware, Right, Left, Monitor, Query, Recover };

inline bool fast_sim_requested(int argc, char *argv[])
{
	return argc == 3 && !strcmp(argv[1], "sim") && !strcmp(argv[2], "fast-dma");
}

// A test option inside the simulation session, never a new authority.
struct SimulationPoll {
	bool active{};
	void update(bool requested, Session session, bool revoked, void (*set_fast)(bool))
	{
		const bool next = requested && session == Session::Sim && !revoked;
		if (active != next) {
			set_fast(next);
			active = next;
		}
	}
};

inline Session select_session(int argc, char *argv[])
{
	if (argc == 2 && !strcmp(argv[1], "monitor")) { return Session::Monitor; }
	if (argc == 2 && !strcmp(argv[1], "query")) { return Session::Query; }
	if ((argc == 2 && !strcmp(argv[1], "sim")) || fast_sim_requested(argc, argv)) { return Session::Sim; }
	if (argc == 2 && !strcmp(argv[1], "shadow")) { return Session::Shadow; }
	if (argc == 3 && !strcmp(argv[2], "confirm")) {
		if (!strcmp(argv[1], "recover")) { return Session::Recover; }
		if (!strcmp(argv[1], "hardware")) { return Session::Hardware; }
		if (!strcmp(argv[1], "bench-right")) { return Session::Right; }
		if (!strcmp(argv[1], "bench-left")) { return Session::Left; }
	}
	return Session::Off;
}

inline bool can_write(Session s)
{
	return s == Session::Hardware || s == Session::Right || s == Session::Left;
}

inline bool telemetry(Session s)
{
	return s == Session::Monitor || s == Session::Query || s == Session::Recover;
}

inline bool compatible(Session s, int enable, int shadow)
{
	switch (s) {
	case Session::Sim: return true;
	case Session::Shadow: return enable == 0 && shadow == 1;
	case Session::Hardware: return enable == 1 && shadow == 0;
	case Session::Monitor:
	case Session::Query:
	case Session::Recover:
	case Session::Left:
	case Session::Right: return enable == 0 && shadow == 0;
	default: return false;
	}
}

template<class Armed, class Status>
bool disarmed(uint64_t now, const Armed &a, const Status &s)
{
	return gate(now, a, s, false, true, false) == Gate::Disarmed
	       && !a.kill && !a.lockdown && !a.termination && !a.in_esc_calibration_mode && !s.failsafe;
}

// Owned by the MAVLink sender. Receiver refreshes this only through a
// generation token. No changes to stream configuration or persistent rates.
struct QuietWindow {
	uint32_t generation{};
	uint64_t until{};
	bool active(uint32_t current, uint32_t request, uint64_t now)
	{
		if (request && request == current) {
			generation = current;
			until = now + 100000;
		}
		if (!current || generation != current || now >= until) {
			generation = 0;
		}
		return generation != 0;
	}
};

// The receiver owns the Rust simulation state. Never carry it across driver
// lifetimes, an authority loss or a quiet link. Step zero explicitly resets it.
struct SimulationEpoch {
	uint32_t generation{};
	uint64_t last{};
	bool accept(uint32_t current, uint64_t now, bool reset)
	{
		if (current == 0 || generation != current || !fresh(now, last, 100000)) {
			generation = 0;
		}
		if (current && reset) { generation = current; }
		if (!generation) { return false; }
		last = now;
		return true;
	}
};
}

extern "C" uint32_t ron_sim_generation();
