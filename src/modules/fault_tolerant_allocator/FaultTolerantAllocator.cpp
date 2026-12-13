#include "FaultTolerantAllocator.hpp"

#include <drivers/drv_hrt.h>
#include <mathlib/math/Functions.hpp>

ModuleBase::Descriptor FaultTolerantAllocator::desc{task_spawn, custom_command, print_usage};

FaultTolerantAllocator::FaultTolerantAllocator() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": cycle"))
{
	_actuator_motors_pub.advertise();
	_control_allocator_status_pub.advertise();
}

FaultTolerantAllocator::~FaultTolerantAllocator()
{
	perf_free(_loop_perf);
}

bool FaultTolerantAllocator::init()
{
	if (!_vehicle_torque_setpoint_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void FaultTolerantAllocator::Run()
{
	if (should_exit()) {
		_vehicle_torque_setpoint_sub.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_loop_perf);

	if (_parameter_update_sub.updated()) {
		parameter_update_s pu;
		_parameter_update_sub.copy(&pu);
		updateParams();
	}

	vehicle_thrust_setpoint_s thrust_sp;

	if (_vehicle_thrust_setpoint_sub.update(&thrust_sp)) {
		_thrust_z = PX4_ISFINITE(thrust_sp.xyz[2]) ? thrust_sp.xyz[2] : 0.f;
	}

	rotor_effectiveness_s re;

	if (_rotor_effectiveness_sub.update(&re)) {
		for (int i = 0; i < 4; i++) {
			_eta[i] = (_param_use_est.get() && re.active && PX4_ISFINITE(re.effectiveness[i])) ? re.effectiveness[i] : 1.f;
		}
	}

	vehicle_torque_setpoint_s torque_sp;

	if (_vehicle_torque_setpoint_sub.update(&torque_sp)) {
		const float g[3] = {_param_g_roll.get(), _param_g_pitch.get(), _param_g_yaw.get()};
		const float b[3] = {_param_b_roll.get(), _param_b_pitch.get(), _param_b_yaw.get()};
		float req[3];

		for (int k = 0; k < 3; k++) {
			const float tau = PX4_ISFINITE(torque_sp.xyz[k]) ? torque_sp.xyz[k] : 0.f;
			req[k] = tau * g[k] / b[k];
		}

		const float S = 4.f * math::max(-_thrust_z, 0.f);
		_last = QuadFaultTolerantAllocation::allocate(req[0], req[1], req[2], S, _eta);

		if (_last.yaw_reduced) { _yaw_reduced_count++; }

		if (_last.thrust_reduced) { _thrust_reduced_count++; }

		actuator_motors_s motors{};
		motors.timestamp_sample = torque_sp.timestamp_sample;

		for (int i = 0; i < actuator_motors_s::NUM_CONTROLS; i++) {
			motors.control[i] = (i < 4) ? _last.u[i] : NAN;
		}

		motors.timestamp = hrt_absolute_time();
		_actuator_motors_pub.publish(motors);

		// saturation feedback in the units of the torque setpoint
		control_allocator_status_s status{};
		const float alloc[3] = {_last.r, _last.p, _last.y};
		bool achieved = true;

		for (int k = 0; k < 3; k++) {
			status.unallocated_torque[k] = (req[k] - alloc[k]) * b[k] / g[k];
			achieved &= fabsf(status.unallocated_torque[k]) < 1e-4f;
		}

		status.torque_setpoint_achieved = achieved;
		status.unallocated_thrust[2] = -(S - _last.s) / 4.f;
		status.thrust_setpoint_achieved = !_last.thrust_reduced;

		for (int i = 0; i < 4; i++) {
			status.actuator_saturation[i] = _last.u[i] >= 1.f ? control_allocator_status_s::ACTUATOR_SATURATION_UPPER
							: (_last.u[i] <= 0.f ? control_allocator_status_s::ACTUATOR_SATURATION_LOWER
							   : control_allocator_status_s::ACTUATOR_SATURATION_OK);
		}

		status.timestamp = motors.timestamp;
		_control_allocator_status_pub.publish(status);
	}

	perf_end(_loop_perf);
}

int FaultTolerantAllocator::print_status()
{
	PX4_INFO("eta [%.2f %.2f %.2f %.2f] (%s), u [%.2f %.2f %.2f %.2f], yaw reduced %d, thrust reduced %d",
		 (double)_eta[0], (double)_eta[1], (double)_eta[2], (double)_eta[3], _param_use_est.get() ? "estimate" : "assumed",
		 (double)_last.u[0], (double)_last.u[1], (double)_last.u[2], (double)_last.u[3], _yaw_reduced_count,
		 _thrust_reduced_count);
	perf_print_counter(_loop_perf);
	return 0;
}

int FaultTolerantAllocator::task_spawn(int argc, char *argv[])
{
	FaultTolerantAllocator *instance = new FaultTolerantAllocator();

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;
	return PX4_ERROR;
}

int FaultTolerantAllocator::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int FaultTolerantAllocator::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Control allocation for a quad X that uses the estimated rotor effectiveness and gives up
yaw before thrust (priorities roll/pitch > thrust > yaw). Replaces control_allocator: start
it, then stop control_allocator.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("fault_tolerant_allocator", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int fault_tolerant_allocator_main(int argc, char *argv[])
{
	return ModuleBase::main(FaultTolerantAllocator::desc, argc, argv);
}
