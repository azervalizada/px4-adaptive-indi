#include "McIndiRateControl.hpp"

#include <drivers/drv_hrt.h>
#include <mathlib/math/Functions.hpp>

using namespace matrix;

ModuleBase::Descriptor McIndiRateControl::desc{task_spawn, custom_command, print_usage};

McIndiRateControl::McIndiRateControl(bool vtol) :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_vehicle_thrust_setpoint_pub(vtol ? ORB_ID(vehicle_thrust_setpoint_virtual_mc) : ORB_ID(vehicle_thrust_setpoint)),
	_vehicle_torque_setpoint_pub(vtol ? ORB_ID(vehicle_torque_setpoint_virtual_mc) : ORB_ID(vehicle_torque_setpoint)),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": cycle"))
{
	_vehicle_status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	parameters_updated();
}

McIndiRateControl::~McIndiRateControl()
{
	perf_free(_loop_perf);
}

bool McIndiRateControl::init()
{
	if (!_vehicle_angular_velocity_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void McIndiRateControl::parameters_updated()
{
	_indi.setGains(Vector3f(_param_indi_k_roll.get(), _param_indi_k_pitch.get(), _param_indi_k_yaw.get()));
	_indi.setEffectiveness(Vector3f(_param_indi_g_roll.get(), _param_indi_g_pitch.get(), _param_indi_g_yaw.get()));

	if (_indi.sampleRate() > 0.f) {
		_indi.configureFilters(_indi.sampleRate(), _param_indi_act_tau.get(),
				       _param_imu_gyro_cutoff.get(), _param_imu_dgyro_cutoff.get(),
				       _param_indi_yaw_cutoff.get());
	}
}

void McIndiRateControl::updateSampleRate(float dt)
{
	// the filters must run at the loop rate: average dt over windows of 250 samples and
	// reconfigure when the rate moves by more than 10 %
	_dt_sum += dt;
	_dt_samples++;

	if (_dt_samples < 250) {
		return;
	}

	const float fs = _dt_samples / _dt_sum;
	_dt_sum = 0.f;
	_dt_samples = 0;

	if (_indi.sampleRate() <= 0.f || fabsf(fs - _indi.sampleRate()) > 0.1f * _indi.sampleRate()) {
		_indi.configureFilters(fs, _param_indi_act_tau.get(),
				       _param_imu_gyro_cutoff.get(), _param_imu_dgyro_cutoff.get(),
				       _param_indi_yaw_cutoff.get());
		PX4_INFO("filters configured for %.0f Hz", (double)fs);
	}
}

void McIndiRateControl::Run()
{
	if (should_exit()) {
		_vehicle_angular_velocity_sub.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_loop_perf);

	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		updateParams();
		parameters_updated();
	}

	vehicle_angular_velocity_s angular_velocity;

	if (_vehicle_angular_velocity_sub.update(&angular_velocity)) {

		const hrt_abstime now = angular_velocity.timestamp_sample;
		const float dt = math::constrain(((now - _last_run) * 1e-6f), 0.000125f, 0.02f);

		if (_last_run != 0) {
			updateSampleRate(dt);
		}

		_last_run = now;

		const Vector3f rates{angular_velocity.xyz};
		const Vector3f angular_accel{angular_velocity.xyz_derivative};

		_vehicle_control_mode_sub.update(&_vehicle_control_mode);
		_vehicle_status_sub.update(&_vehicle_status);

		vehicle_land_detected_s vehicle_land_detected;

		if (_vehicle_land_detected_sub.update(&vehicle_land_detected)) {
			_landed = vehicle_land_detected.landed;
		}

		vehicle_rates_setpoint_s vehicle_rates_setpoint;

		if (_vehicle_rates_setpoint_sub.update(&vehicle_rates_setpoint)) {
			_rates_setpoint(0) = PX4_ISFINITE(vehicle_rates_setpoint.roll)  ? vehicle_rates_setpoint.roll  : rates(0);
			_rates_setpoint(1) = PX4_ISFINITE(vehicle_rates_setpoint.pitch) ? vehicle_rates_setpoint.pitch : rates(1);
			_rates_setpoint(2) = PX4_ISFINITE(vehicle_rates_setpoint.yaw)   ? vehicle_rates_setpoint.yaw   : rates(2);
			_thrust_setpoint = Vector3f(vehicle_rates_setpoint.thrust_body);
		}

		control_allocator_status_s allocator_status;

		if (_control_allocator_status_sub.update(&allocator_status)) {
			_unallocated_torque = allocator_status.torque_setpoint_achieved ? Vector3f{}
					      : Vector3f(allocator_status.unallocated_torque);
			_allocator_status_time = allocator_status.timestamp;
		}

		if (hrt_elapsed_time(&_allocator_status_time) > 50_ms) {
			_unallocated_torque.zero();
		}

		if (_vehicle_control_mode.flag_control_rates_enabled) {

			Vector3f torque_setpoint{};

			// publish every step, also before the filters are configured: in SITL lockstep the
			// simulator only advances once the control chain has produced actuator outputs
			const bool active = _vehicle_control_mode.flag_armed && !_landed && _indi.sampleRate() > 0.f
					    && _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;

			if (active) {
				// what the vehicle actually got last step: the command minus what the allocator could not produce
				const Vector3f tau_applied = _torque_prev - _unallocated_torque;
				torque_setpoint = _indi.update(rates, _rates_setpoint, angular_accel, tau_applied);

				for (int i = 0; i < 3; i++) {
					torque_setpoint(i) = PX4_ISFINITE(torque_setpoint(i)) ? math::constrain(torque_setpoint(i), -1.f, 1.f) : 0.f;
				}

			} else {
				// on the ground, disarmed, or in fixed-wing flight: no increments, start from zero
				_indi.reset();
			}

			_torque_prev = torque_setpoint;

			vehicle_thrust_setpoint_s vehicle_thrust_setpoint{};
			vehicle_torque_setpoint_s vehicle_torque_setpoint{};
			_thrust_setpoint.copyTo(vehicle_thrust_setpoint.xyz);
			torque_setpoint.copyTo(vehicle_torque_setpoint.xyz);

			vehicle_thrust_setpoint.timestamp_sample = angular_velocity.timestamp_sample;
			vehicle_thrust_setpoint.timestamp = hrt_absolute_time();
			_vehicle_thrust_setpoint_pub.publish(vehicle_thrust_setpoint);

			vehicle_torque_setpoint.timestamp_sample = angular_velocity.timestamp_sample;
			vehicle_torque_setpoint.timestamp = hrt_absolute_time();
			_vehicle_torque_setpoint_pub.publish(vehicle_torque_setpoint);
		}
	}

	perf_end(_loop_perf);
}

int McIndiRateControl::print_status()
{
	PX4_INFO("loop rate %.0f Hz, tau_f [%.3f %.3f %.3f], alpha_ref [%.2f %.2f %.2f]",
		 (double)_indi.sampleRate(),
		 (double)_indi.tauFiltered()(0), (double)_indi.tauFiltered()(1), (double)_indi.tauFiltered()(2),
		 (double)_indi.alphaRef()(0), (double)_indi.alphaRef()(1), (double)_indi.alphaRef()(2));
	perf_print_counter(_loop_perf);
	return 0;
}

int McIndiRateControl::task_spawn(int argc, char *argv[])
{
	bool vtol = (argc > 1) && (strcmp(argv[1], "vtol") == 0);

	McIndiRateControl *instance = new McIndiRateControl(vtol);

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

int McIndiRateControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int McIndiRateControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Multicopter angular-rate controller using Incremental Nonlinear Dynamic Inversion (INDI).
Drop-in replacement for mc_rate_control (stop that one first). Torque-level INDI with
synchronous filtering of the applied torque and the measured angular acceleration.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("mc_indi_rate_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_ARG("vtol", "VTOL mode", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int mc_indi_rate_control_main(int argc, char *argv[])
{
	return ModuleBase::main(McIndiRateControl::desc, argc, argv);
}
