#include "Stage.hpp"
#include "Odometry.hpp"
#include "WheelAid.hpp"
#include "Session.hpp"
#include <uORB/topics/vehicle_odometry.h>
#include "BalanceCg.hpp"
#include <matrix/matrix/math.hpp>
#include <px4_platform_common/module_params.h>
#include <uORB/topics/ron_drive_feedback.h>
#include <uORB/topics/ron_odometry.h>
#include <uORB/topics/vehicle_attitude.h>

class RonEstimator final : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	RonEstimator() : ModuleParams(nullptr), ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default) {}
	static int spawn(int argc, char **)
	{
		if (argc != 1) { return PX4_ERROR; }
		auto *e = new RonEstimator();
		if (!e) { return PX4_ERROR; }
		desc.object.store(e);
		desc.task_id = task_id_is_work_queue;
		e->ScheduleOnInterval(4000);
		return PX4_OK;
	}
	static int usage(const char *)
	{
		PRINT_MODULE_USAGE_NAME(MODULE_NAME, "estimator");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return PX4_OK;
	}
	static int custom(int, char **) { return usage(nullptr); }
	void Run() override;
private:
	uORB::Subscription _feedback{ORB_ID(ron_drive_feedback)};
	uORB::Subscription _attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Publication<ron_odometry_s> _odom_pub{ORB_ID(ron_odometry)};
	ron::Odometry _odom{};
	ron::WheelAid _aid{};
	uORB::Publication<vehicle_odometry_s> _velocity_pub{ORB_ID(vehicle_visual_odometry)};
	uint64_t _session{};
	DEFINE_PARAMETERS(
		(ParamBool<px4::params::ODRV_OD_AID>) _param_aid,
		(ParamFloat<px4::params::ODRV_OD_RADIUS>) _param_radius,
		(ParamFloat<px4::params::ODRV_OD_TRACK>) _param_track
	)
};

ModuleBase::Descriptor RonEstimator::desc{spawn, custom, usage};
extern "C" __EXPORT int ron_estimator_main(int argc, char **argv)
{
	return ModuleBase::main(RonEstimator::desc, argc, argv);
}

void RonEstimator::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup(desc);
		return;
	}
	ron_drive_feedback_s w{};
	if (!_feedback.update(&w) || !w.session || !ron::fresh(hrt_absolute_time(), w.timestamp, 8000)) { return; }
	if (_session != w.session) {
		updateParams();
		_session = w.session;
		_odom = {};
		_aid.segment = 0;
	}
	vehicle_attitude_s attitude{};
	_attitude_sub.copy(&attitude);
	const hrt_abstime now = hrt_absolute_time();
	const matrix::Quatf q(attitude.q);
	const float norm = q.norm_squared();
	const bool ok = ron::finite_float(norm) && norm > 0.99f && norm < 1.01f;
	const matrix::Eulerf euler(ok ? q : matrix::Quatf(1.f, 0.f, 0.f, 0.f));
	const ron::OdomSample sample{
		w.encoder_us[0], w.encoder_us[1], attitude.timestamp_sample,
		w.turns[0], w.turns[1],
		euler.theta(), euler.psi(), _param_radius.get(), _param_track.get(),
		w.direction[0], w.direction[1], attitude.quat_reset_counter,
		uint32_t(ok && fabsf(euler.phi()) < 1.3f && w.ready)
	};
	ron_odometry_s message{};

	if (_odom.update(now, sample, message)) {
		_odom_pub.publish(message);
		if (_param_aid.get() && w.mode == uint8_t(ron::Session::Hardware) && !w.fault && w.configured) {
			vehicle_odometry_s velocity{};
			if (_aid.sample(now, message, euler.theta(), euler.phi(), velocity)) {
				_velocity_pub.publish(velocity);
			}
		}
	}
}
