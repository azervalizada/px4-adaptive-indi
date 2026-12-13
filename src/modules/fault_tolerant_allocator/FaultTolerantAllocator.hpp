/**
 * @file FaultTolerantAllocator.hpp
 *
 * Replacement for control_allocator on a quad X: allocates with the estimated rotor
 * effectiveness and the priorities roll/pitch > thrust > yaw (QuadFaultTolerantAllocation).
 * Publishes actuator_motors and control_allocator_status (the latter is the saturation
 * feedback the rate controllers use).
 *
 * Unit conversion: a normalized torque tau maps to angular acceleration G tau (INDI_G_*),
 * and one unit of effective thrust differential to b (REE_B_*), so R = G_r tau_r / b_r.
 * Collective: S = 4 |thrust_z|.
 */
#pragma once

#include "QuadFaultTolerantAllocation.hpp"

#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/control_allocator_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/rotor_effectiveness.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>

using namespace time_literals;

class FaultTolerantAllocator : public ModuleBase, public ModuleParams, public px4::WorkItem
{
public:
	static Descriptor desc;

	FaultTolerantAllocator();
	~FaultTolerantAllocator() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();
	int print_status() override;

private:
	void Run() override;

	uORB::SubscriptionCallbackWorkItem _vehicle_torque_setpoint_sub{this, ORB_ID(vehicle_torque_setpoint)};
	uORB::Subscription _vehicle_thrust_setpoint_sub{ORB_ID(vehicle_thrust_setpoint)};
	uORB::Subscription _rotor_effectiveness_sub{ORB_ID(rotor_effectiveness)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::Publication<actuator_motors_s> _actuator_motors_pub{ORB_ID(actuator_motors)};
	uORB::Publication<control_allocator_status_s> _control_allocator_status_pub{ORB_ID(control_allocator_status)};

	float _eta[4] {1.f, 1.f, 1.f, 1.f};
	float _thrust_z{0.f};
	QuadFaultTolerantAllocation::Result _last{};
	int _yaw_reduced_count{0};
	int _thrust_reduced_count{0};

	perf_counter_t _loop_perf;

	DEFINE_PARAMETERS(
		(ParamBool<px4::params::FTA_USE_EST>) _param_use_est,
		(ParamFloat<px4::params::INDI_G_ROLL>) _param_g_roll,
		(ParamFloat<px4::params::INDI_G_PITCH>) _param_g_pitch,
		(ParamFloat<px4::params::INDI_G_YAW>) _param_g_yaw,
		(ParamFloat<px4::params::REE_B_ROLL>) _param_b_roll,
		(ParamFloat<px4::params::REE_B_PITCH>) _param_b_pitch,
		(ParamFloat<px4::params::REE_B_YAW>) _param_b_yaw
	)
};
