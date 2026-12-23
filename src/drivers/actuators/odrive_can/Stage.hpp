#pragma once
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include "BalanceGate.hpp"

namespace ron
{
// Neither stage has a CAN handle or any output authority.
template<class Algorithm>
class Stage final : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	Stage() : ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default) {}

	static int spawn(int argc, char **)
	{
		if (argc != 1) { return PX4_ERROR; }
		auto *worker = new Stage();

		if (!worker) { return PX4_ERROR; }

		desc.object.store(worker);
		desc.task_id = task_id_is_work_queue;

		if (!worker->_input.registerCallback()) {
			desc.object.store(nullptr);
			desc.task_id = -1;
			delete worker;
			return PX4_ERROR;
		}

		// Service stop requests even when the upstream module is absent.
		worker->ScheduleOnInterval(100000, 100000);
		return PX4_OK;
	}

	static int usage(const char *)
	{
		PRINT_MODULE_USAGE_NAME(MODULE_NAME, "controller");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return PX4_OK;
	}

	static int custom(int, char **) { return usage(nullptr); }

	void Run() override
	{
		if (should_exit()) {
			_input.unregisterCallback();
			ScheduleClear();
			exit_and_cleanup(desc);
			return;
		}

		typename Algorithm::Input sample{};

		if (_input.update(&sample) && sample.timestamp > _last
		    && fresh(hrt_absolute_time(), sample.timestamp, 4000)) {
			_last = sample.timestamp;
			_output.publish(Algorithm::step(sample));
		}
	}

private:
	uint64_t _last{};
	uORB::SubscriptionCallbackWorkItem _input{this, Algorithm::input()};
	uORB::Publication<typename Algorithm::Output> _output{Algorithm::output()};
};

template<class A>
ModuleBase::Descriptor Stage<A>::desc{Stage<A>::spawn, Stage<A>::custom, Stage<A>::usage};
}
