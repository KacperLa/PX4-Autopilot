#pragma once
#include "BalanceGate.hpp"


namespace ron
{
// One per physical axis. No authority to command motion. Once isolated,
// no frame may feed this node again during this driver session.
struct DriveLink {
	static constexpr uint64_t PollUs = 100000;
	static constexpr uint64_t ReplyUs = 80000;
	static constexpr uint64_t IdleUs = 150000;
	static constexpr uint64_t StartupUs = 200000;
	enum class Action { Wait, Query, Isolate };
	uint64_t opened{}, requested{}, answered{}, stopping{};
	bool isolated{};

	void expect_idle(uint64_t now)
	{
		if (!stopping) { stopping = now; }
	}

	Action step(uint64_t now, uint64_t heartbeat, uint64_t encoder, bool idle, bool idle_required)
	{
		if (isolated) { return Action::Wait; }
		if (!opened) { opened = now; }
		const bool live = fresh(now, heartbeat, IdleUs) && fresh(now, encoder, 30000);
		if (!live) {
			if (!requested && !stopping && fresh(now, opened, StartupUs)) { return Action::Wait; }
			return Action::Isolate;
		}

		// Legacy RTR replies have no transaction ID. Require an eight-byte
		// response received after this request, with one request outstanding.
		if (requested && (answered <= requested || answered > now || answered - requested > ReplyUs)) {
			if (!fresh(now, requested, ReplyUs)) { return Action::Isolate; }
			return Action::Wait;
		}

		if (stopping) {
			if (!idle || heartbeat <= stopping) {
				return fresh(now, stopping, IdleUs) ? Action::Wait : Action::Isolate;
			}
			if (heartbeat - stopping > IdleUs) { return Action::Isolate; }
			stopping = 0;
		}
		if (idle_required && !idle) { return Action::Isolate; }
		if (requested && now - requested < PollUs) { return Action::Wait; }
		requested = now;
		return Action::Query;
	}
};
}
