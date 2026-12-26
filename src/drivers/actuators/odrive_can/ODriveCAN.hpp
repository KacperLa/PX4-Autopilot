/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include "CANSimple.hpp"
#include "DriveState.hpp"
#ifdef RON_BALANCE
#include "Balance.hpp"
#include "Odometry.hpp"
#include <uORB/topics/ron_odometry.h>
#include <uORB/topics/ron_balance_trace.h>
#include "DriveDiagnostics.hpp"
#include "WheelJournal.hpp"
#ifdef RON_UNIFIED
#include "Session.hpp"
#include "DriveLink.hpp"
#include "ControlSample.hpp"
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/ron_drive_feedback.h>
#include <uORB/topics/ron_drive_command.h>
#endif
#include <uORB/topics/actuator_outputs.h>
#include <uORB/topics/actuator_test.h>
#include <uORB/topics/ron_drive_status.h>
#include <uORB/topics/ron_drive_clear.h>
#endif

#include <lib/mixer_module/mixer_module.hpp>
#include <lib/battery/battery.h>
#include <px4_platform_common/module.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/wheel_encoders.h>

class ODriveCAN : public ModuleBase, public OutputModuleInterface
{
public:
	static Descriptor desc;

	ODriveCAN();
	~ODriveCAN() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

	int init();
	void Run() override;
	bool updateOutputs(float outputs[MAX_ACTUATORS], unsigned num_outputs,
			   unsigned num_control_groups_updated) override;

private:
	static constexpr unsigned AxisCount{2};
	static constexpr uint64_t CommandPeriodUs{20'000};
	static constexpr uint64_t IdleRepeatUs{100'000};
	static constexpr uint64_t BatteryRequestPeriodUs{100'000};
	static constexpr uint64_t ClosedLoopEntryTimeoutUs{1'000'000};

	using DriverState = ron::DriverState;
	struct Axis {
		odrive_can::Heartbeat heartbeat{};
		odrive_can::EncoderEstimates encoder{};
		odrive_can::BusVoltageCurrent bus{};
		hrt_abstime heartbeat_timestamp{0};
		hrt_abstime encoder_timestamp{0};
		hrt_abstime bus_timestamp{0};
		float applied_setpoint{0.f};
	};

	bool drive(hrt_abstime now, float right, float left);
#ifdef RON_BALANCE
#ifdef RON_UNIFIED
	ron::Session _session{ron::Session::Off};
	uint32_t _generation{};
	bool _revoked{};
	bool _config_changed{};
	bool configuration_changed();
	ron::DriveLink _link[AxisCount]{};
	void service_links(hrt_abstime now);
	void stop_once();
	bool _clear_window{}; // Only during the guarded board-wide clear.
	bool _fast_dma{};
	ron::SimulationPoll _poll{};
	bool session_disarmed();
	void monitor();
	uORB::Publication<ron_drive_feedback_s> _feedback_pub{ORB_ID(ron_drive_feedback)};
	uORB::SubscriptionCallbackWorkItem _command_sub{this, ORB_ID(ron_drive_command)};
	bool _registered{};
	hrt_abstime _session_id{}, _first_feedback{}, _last_command{};
	void publish_snapshot(hrt_abstime now);
	void service_motion(hrt_abstime now);
#else
	struct ControlCycle {
		BalanceInput in;
		vehicle_attitude_s attitude;
		vehicle_angular_velocity_s rates;
		hrt_abstime now, elapsed;
		int mode, sat_ms, run_ms;
		ron::Gate original_gate;
		bool active, shadow, cg_valid, feedback, valid_q, enabled, protections, settings;
	};
	void finish_cycle(const ControlCycle &cycle, BalanceOutput out, bool valid);
	void balance();
	void update_odometry();
	ron::Odometry _odom{};
	uORB::Publication<ron_odometry_s> _odom_pub{ORB_ID(ron_odometry)};
#endif
	void report_feedback(hrt_abstime now, bool poll_bus);
	void bench(hrt_abstime now, bool allowed, bool transient, hrt_abstime dt);
	void log_outputs(hrt_abstime now, ron_balance_trace_s &t);
	ron::Bench _bench{};
	ron::WheelJournal _journal{};
	uint32_t _sequence{};
#ifdef RON_UNIFIED
	uint8_t _battery_axis{};
	bool _details_requested{};
	hrt_abstime _details_until{};
	static constexpr OutputFunction WheelFunctions[2]{OutputFunction::Motor1, OutputFunction::Motor2};
	ActuatorTest _wheel_test{WheelFunctions};
	ActuatorTest::SingleMotor _single{};
#else
	uORB::Subscription _test_sub{ORB_ID(actuator_test)};
#endif
	uORB::Publication<actuator_outputs_s> _debug_pub{ORB_ID(actuator_outputs_debug)};
	void diagnostics(hrt_abstime now, bool safe);
	ron::DriveDetail _detail[2]{};
	ron::ClearGuard _clear{};
	ron_drive_status_s _diag{};
	hrt_abstime _last_detail_request{};
	uint8_t _poll_index{};
	uORB::Subscription _clear_sub{ORB_ID(ron_drive_clear)};
	uORB::Publication<ron_drive_status_s> _diag_pub{ORB_ID(ron_drive_status)};
	uORB::Subscription _armed_sub{ORB_ID(actuator_armed)};
	uORB::Subscription _status_sub{ORB_ID(vehicle_status)};
#ifdef RON_UNIFIED
	hrt_abstime _balance_tick{}, _peak_interval{}, _tick_start{};
	uORB::Publication<ron_balance_trace_s> _trace_pub{ORB_ID(ron_balance_trace)};
#else
	uORB::Subscription _attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _rate_sub{ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _request_sub{ORB_ID(ron_balance_setpoint)};
	hrt_abstime _balance_tick{0};
	hrt_abstime _peak_interval{0};
	hrt_abstime _active_since{0};
	hrt_abstime _last_report{0};
	DriverState _reported_state{DriverState::Disarmed};
	ron::Dwell _dwell{};
	ron::Compensation _cg{};
	BalanceGuard _guard{};
	BalanceOutput _shadow{};
	uORB::Publication<ron_balance_trace_s> _trace_pub{ORB_ID(ron_balance_trace)};
	uint32_t _peak_work{}, _late_ticks{};
	hrt_abstime _tick_start{};
	uORB::Subscription _cg_sub{ORB_ID(ron_balance_cg)};
	uORB::Publication<ron_balance_status_s> _balance_pub{ORB_ID(ron_balance_status)};
#endif
	hrt_abstime _last_feedback{0};
	uint8_t _reset_counter{0};
	bool _saw_disarm{false};
#endif
	bool open_can();
	void close_can();
	void receive_frames();
	bool transmit(const odrive_can::Frame &frame);
	bool transmit_both(const odrive_can::Frame &right, const odrive_can::Frame &left);
	bool send_setpoints(float right, float left);
	bool send_zero_and_idle();
	bool axes_ready(hrt_abstime now) const;
	bool axes_closed_loop(hrt_abstime now) const;
	bool configuration_valid() const;
	void enter_fault(const char *reason, uint8_t code = 7);
	void publish_feedback(hrt_abstime now);
	void publish_esc_status(hrt_abstime now);
	void publish_battery(hrt_abstime now);
	float slew(unsigned axis, float target, float rate, hrt_abstime now);
	uint8_t configured_node(unsigned axis) const;

	MixingOutput _mixing_output{"ODRV", AxisCount, *this, MixingOutput::SchedulingPolicy::Auto, false, true};
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};
	uORB::Publication<wheel_encoders_s> _wheel_encoders_pub{ORB_ID(wheel_encoders)};
	uORB::Publication<esc_status_s> _esc_status_pub{ORB_ID(esc_status)};
	Battery _battery{1, this, CommandPeriodUs, battery_status_s::SOURCE_POWER_MODULE};

	Axis _axes[AxisCount]{};
	DriverState _state{DriverState::Disarmed};
	int _fd{-1};
	hrt_abstime _last_control_update{0};
	hrt_abstime _last_output_update{0};
	hrt_abstime _state_transition_timestamp{0};
	hrt_abstime _last_idle_command{0};
	hrt_abstime _last_battery_request{0};
	uint16_t _esc_counter{0};
	uint32_t _tx_error_count{0};
	uint32_t _tx_write_error_count{0};
	uint32_t _rx_frame_count{0};
	int _last_tx_errno{0};
	ssize_t _last_write_result{0};
	uint32_t _can_baud{0};
	uint8_t _fault_id{0};
	char _fault_reason[64]{"none"};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::ODRV_BAL_SHDW>) _param_bal_shdw,
		(ParamInt<px4::params::ODRV_BAL_SAT>) _param_bal_sat,
		(ParamInt<px4::params::ODRV_BAL_RUN>) _param_bal_run,
		(ParamFloat<px4::params::ODRV_CG_LEAD>) _param_cg_lead,
		(ParamFloat<px4::params::ODRV_CG_FF>) _param_cg_ff,
		(ParamFloat<px4::params::ODRV_EXT_V>) _param_ext_v,
		(ParamFloat<px4::params::ODRV_EXT_Y>) _param_ext_y,
		(ParamInt<px4::params::ODRV_CG_MODE>) _param_cg_mode,
		(ParamFloat<px4::params::ODRV_CG_MAX>) _param_cg_max,
		(ParamFloat<px4::params::ODRV_CG_SLEW>) _param_cg_slew,
		(ParamInt<px4::params::ODRV_CG_TMO>) _param_cg_tmo,
		(ParamFloat<px4::params::ODRV_BAL_TILT>) _param_tilt,
		(ParamFloat<px4::params::ODRV_BAL_RATE>) _param_rate_limit,
		(ParamInt<px4::params::ODRV_BAL_DWELL>) _param_dwell,
		(ParamInt<px4::params::ODRV_BAL_EN>) _param_balance,
		(ParamFloat<px4::params::ODRV_BAL_KP>) _param_kp,
		(ParamFloat<px4::params::ODRV_BAL_KD>) _param_kd,
		(ParamFloat<px4::params::ODRV_BAL_KV>) _param_kv,
		(ParamFloat<px4::params::ODRV_BAL_KY>) _param_ky,
		(ParamFloat<px4::params::ODRV_BAL_TRIM>) _param_trim,
		(ParamFloat<px4::params::ODRV_BAL_VMAX>) _param_speed_limit,
		(ParamFloat<px4::params::ODRV_OD_RADIUS>) _param_radius,
		(ParamFloat<px4::params::ODRV_OD_TRACK>) _param_track,
		(ParamInt<px4::params::ODRV_BAL_DIR_R>) _param_right_sign,
		(ParamInt<px4::params::ODRV_BAL_DIR_L>) _param_left_sign,
		(ParamInt<px4::params::ODRV_NODE_R>) _param_node_right,
		(ParamInt<px4::params::ODRV_NODE_L>) _param_node_left,
		(ParamInt<px4::params::ODRV_CTRL_MODE>) _param_control_mode,
		(ParamFloat<px4::params::ODRV_MAX_VEL>) _param_max_velocity,
		(ParamFloat<px4::params::ODRV_MAX_TRQ>) _param_max_torque,
		(ParamFloat<px4::params::ODRV_SLEW_VEL>) _param_velocity_slew,
		(ParamFloat<px4::params::ODRV_SLEW_TRQ>) _param_torque_slew,
		(ParamInt<px4::params::ODRV_CMD_TMO>) _param_command_timeout_ms,
		(ParamInt<px4::params::ODRV_HB_TMO>) _param_heartbeat_timeout_ms,
		(ParamInt<px4::params::ODRV_FB_TMO>) _param_feedback_timeout_ms,
		(ParamInt<px4::params::ODRV_WDOG_MS>) _param_watchdog_ms
	)
};
