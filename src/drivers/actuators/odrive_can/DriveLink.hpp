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
	static constexpr uint64_t SeparationUs = 12000;
	static constexpr uint64_t RetryUs = 32000;
	enum class Failure : uint8_t { None, Heartbeat, Encoder, Reply, Stop, UnexpectedState, Write };
	Failure failure{};
	uint64_t last_query{}, failed_at{};
	uint32_t retries{}, replies{};
	bool retried{};

	const char *reason() const
	{
		switch (failure) {
		case Failure::Heartbeat: return "heartbeat stale";
		case Failure::Encoder: return "encoder stale";
		case Failure::Reply: return "motor error reply timeout";
		case Failure::Stop: return "idle acknowledgement timeout";
		case Failure::UnexpectedState: return "unexpected non-idle";
		case Failure::Write: return "query write failed";
		default: return "none";
		}
	}

	enum class Action { Wait, Query, Isolate };
	uint64_t opened{}, requested{}, answered{}, stopping{};
	bool isolated{};

	Action fail(uint64_t now, Failure why)
	{
		if (!failed_at) {
			failed_at = now;
			failure = why;
		}
		return Action::Isolate;
	}

	bool spaced(uint64_t now) const { return !fresh(now, last_query, SeparationUs - 1); }

	bool confirmed(uint64_t now) const
	{
		return !isolated && requested && answered > requested && answered <= now
		       && answered - requested <= ReplyUs;
	}

	void reply(uint64_t now)
	{
		// Only the first in-window reply counts. Never let a duplicate
		// overwrite valid evidence, or a late frame reverse isolation.
		if (!isolated && requested && answered <= requested && now > requested && now - requested <= ReplyUs) {
			answered = now;
			++replies;
		}
	}

	void expect_idle(uint64_t now)
	{
		if (!stopping) { stopping = now; }
	}

	Action step(uint64_t now, uint64_t heartbeat, uint64_t encoder, bool idle, bool idle_required, bool slot = true, bool diagnostic = false)
	{
		if (isolated) { return Action::Wait; }
		if (!opened) { opened = now; }
		const bool live = fresh(now, heartbeat, IdleUs) && fresh(now, encoder, 30000);
		if (!live) {
			if (!requested && !stopping && fresh(now, opened, StartupUs)) { return Action::Wait; }
			return fail(now, fresh(now, heartbeat, IdleUs) ? Failure::Encoder : Failure::Heartbeat);
		}

		// A diagnostic retry is part of the same transaction. Never extend
		// the original deadline or retry a clear, stop or motion command.
		if (requested && !confirmed(now)) {
			if (!fresh(now, requested, ReplyUs)) { return fail(now, Failure::Reply); }
			if (diagnostic && !stopping && idle && slot && !retried
			    && now - requested >= RetryUs && now - requested < ReplyUs) {
				retried = true;
				++retries;
				last_query = now;
				return Action::Query;
			}
			return Action::Wait;
		}

		if (stopping) {
			if (!idle || heartbeat <= stopping) {
				return fresh(now, stopping, IdleUs) ? Action::Wait : fail(now, Failure::Stop);
			}
			if (heartbeat - stopping > IdleUs) { return fail(now, Failure::Stop); }
			stopping = 0;
		}
		if (idle_required && !idle) { return fail(now, Failure::UnexpectedState); }
		if (requested && now - requested < PollUs) { return Action::Wait; }
		if (!slot) { return Action::Wait; }
		retried = false;
		last_query = requested = now;
		return Action::Query;
	}
};
}
