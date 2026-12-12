/**
 * @file McIndiRateControl.hpp
 *
 * Multicopter angular-rate controller based on INDI. Drop-in replacement for
 * mc_rate_control: same inputs (vehicle_rates_setpoint, vehicle_angular_velocity) and
 * outputs (vehicle_torque_setpoint, vehicle_thrust_setpoint).
 *
 * Not supported yet: ACRO mode (manual rate setpoints from the sticks), battery scaling.
 */
#pragma once

#include "IndiRateCore.hpp"

#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/matrix/matrix/math.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/control_allocator_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>

using namespace time_literals;

class McIndiRateControl : public ModuleBase, public ModuleParams, public px4::WorkItem
{
public:
	static Descriptor desc;

	McIndiRateControl(bool vtol = false);
	~McIndiRateControl() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();
	int print_status() override;

private:
	void Run() override;
	void parameters_updated();
	void updateSampleRate(float dt);

	IndiRateCore _indi;

	uORB::Subscription _control_allocator_status_sub{ORB_ID(control_allocator_status)};
	uORB::Subscription _vehicle_control_mode_sub{ORB_ID(vehicle_control_mode)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_rates_setpoint_sub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::SubscriptionCallbackWorkItem _vehicle_angular_velocity_sub{this, ORB_ID(vehicle_angular_velocity)};

	uORB::Publication<vehicle_thrust_setpoint_s> _vehicle_thrust_setpoint_pub;
	uORB::Publication<vehicle_torque_setpoint_s> _vehicle_torque_setpoint_pub;

	vehicle_control_mode_s _vehicle_control_mode{};
	vehicle_status_s _vehicle_status{};
	bool _landed{true};

	hrt_abstime _last_run{0};
	float _dt_sum{0.f};
	int _dt_samples{0};

	matrix::Vector3f _rates_setpoint{};
	matrix::Vector3f _thrust_setpoint{};
	matrix::Vector3f _torque_prev{};          ///< torque command of the previous step
	matrix::Vector3f _unallocated_torque{};   ///< from the allocator, 0 when not saturated
	hrt_abstime _allocator_status_time{0};

	perf_counter_t _loop_perf;

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::INDI_K_ROLL>) _param_indi_k_roll,
		(ParamFloat<px4::params::INDI_K_PITCH>) _param_indi_k_pitch,
		(ParamFloat<px4::params::INDI_K_YAW>) _param_indi_k_yaw,
		(ParamFloat<px4::params::INDI_G_ROLL>) _param_indi_g_roll,
		(ParamFloat<px4::params::INDI_G_PITCH>) _param_indi_g_pitch,
		(ParamFloat<px4::params::INDI_G_YAW>) _param_indi_g_yaw,
		(ParamFloat<px4::params::INDI_ACT_TAU>) _param_indi_act_tau,
		(ParamFloat<px4::params::INDI_YAW_CUTOFF>) _param_indi_yaw_cutoff,
		(ParamFloat<px4::params::IMU_GYRO_CUTOFF>) _param_imu_gyro_cutoff,
		(ParamFloat<px4::params::IMU_DGYRO_CUTOFF>) _param_imu_dgyro_cutoff
	)
};
