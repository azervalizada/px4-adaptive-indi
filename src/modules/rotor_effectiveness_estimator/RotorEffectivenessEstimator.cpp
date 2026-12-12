#include "RotorEffectivenessEstimator.hpp"

#include <drivers/drv_hrt.h>
#include <mathlib/math/Functions.hpp>

using namespace matrix;

ModuleBase::Descriptor RotorEffectivenessEstimator::desc{task_spawn, custom_command, print_usage};

RotorEffectivenessEstimator::RotorEffectivenessEstimator() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl), // every gyro sample: the filters assume no gaps
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": cycle"))
{
}

RotorEffectivenessEstimator::~RotorEffectivenessEstimator()
{
	perf_free(_loop_perf);
}

bool RotorEffectivenessEstimator::init()
{
	if (!_vehicle_angular_velocity_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

float RotorEffectivenessEstimator::paramSignature()
{
	return _param_b_roll.get() + 3.f * _param_b_pitch.get() + 7.f * _param_b_yaw.get() + 11.f * _param_k_thr.get()
	       + 13.f * _param_drag_z.get() + 17.f * _param_damp.get() + 19.f * _param_sig_alpha.get()
	       + 23.f * _param_sig_acc.get() + 29.f * _param_forget.get() + 31.f * _param_nis_thr.get()
	       + 37.f * _param_act_tau.get() + 41.f * _param_imu_gyro_cutoff.get() + 43.f * _param_imu_dgyro_cutoff.get()
	       + 47.f * _param_imu_accel_cutoff.get();
}

void RotorEffectivenessEstimator::configure(float fs)
{
	_param_signature = paramSignature();

	RotorEffectivenessRls::Config c{};
	c.b_roll = _param_b_roll.get();
	c.b_pitch = _param_b_pitch.get();
	c.b_yaw = _param_b_yaw.get();
	c.k_thrust = _param_k_thr.get();
	c.drag_z = _param_drag_z.get();
	c.damping = _param_damp.get();
	c.sig_alpha = _param_sig_alpha.get();
	c.sig_acc = _param_sig_acc.get();
	c.forget = math::constrain(_param_forget.get(), 0.9f, 1.f);
	c.nis_thr = _param_nis_thr.get();
	_rls.configure(c, fs);

	const float act_tau = _param_act_tau.get();

	for (int i = 0; i < N; i++) {
		if (act_tau > 1e-4f) {
			_act[i].setCutoffFreq(fs, 1.f / (2.f * M_PI_F * act_tau));

		} else {
			_act[i].setAlpha(1.f);
		}

		_lp_gyro[i].set_cutoff_frequency(fs, _param_imu_gyro_cutoff.get());

		if (!_lp_dgyro[i].setCutoffFreq(fs, _param_imu_dgyro_cutoff.get())) { _lp_dgyro[i].setAlpha(1.f); }

		_lp_accel[i].set_cutoff_frequency(fs, _param_imu_accel_cutoff.get());
	}

	for (int k = 0; k < 3; k++) {
		if (!_lp_omega[k].setCutoffFreq(fs, _param_imu_dgyro_cutoff.get())) { _lp_omega[k].setAlpha(1.f); }
	}

	resetFilters();
	PX4_INFO("configured for %.0f Hz", (double)fs);
}

void RotorEffectivenessEstimator::resetFilters()
{
	for (int i = 0; i < N; i++) {
		_act[i].reset(_u(i));
		_lp_gyro[i].reset(_u(i));
		_lp_dgyro[i].reset(_u(i));
		_lp_accel[i].reset(_u(i));
	}

	for (int k = 0; k < 3; k++) { _lp_omega[k].reset(0.f); }
}

void RotorEffectivenessEstimator::Run()
{
	if (should_exit()) {
		_vehicle_angular_velocity_sub.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_loop_perf);

	if (_parameter_update_sub.updated()) {
		parameter_update_s pu;
		_parameter_update_sub.copy(&pu);
		updateParams();

		// reconfigure (and restart) only if one of this module's parameters changed: parameter
		// updates of other modules must not reset a running estimate
		const float sig = paramSignature();

		if (_rls.sampleRate() > 0.f && fabsf(sig - _param_signature) > 1e-6f * fabsf(_param_signature)) {
			configure(_rls.sampleRate());
		}
	}

	actuator_motors_s motors;

	if (_actuator_motors_sub.update(&motors)) {
		for (int i = 0; i < N; i++) {
			_u(i) = PX4_ISFINITE(motors.control[i]) ? motors.control[i] : 0.f;
		}
	}

	vehicle_acceleration_s acc;

	if (_vehicle_acceleration_sub.update(&acc)) { _a_z = acc.xyz[2]; }

	vehicle_attitude_s att;

	if (_vehicle_attitude_sub.update(&att)) { _q = Quatf(att.q); }

	vehicle_local_position_s lpos;

	if (_vehicle_local_position_sub.update(&lpos)) {
		if (lpos.v_xy_valid && lpos.v_z_valid) {
			_v_ned = Vector3f(lpos.vx, lpos.vy, lpos.vz);
		}

		if (lpos.z_valid) {
			_z = lpos.z;

			if (!_armed) { _z_ground = lpos.z; }
		}
	}

	vehicle_control_mode_s mode;

	if (_vehicle_control_mode_sub.update(&mode)) { _armed = mode.flag_armed; }

	vehicle_land_detected_s land;

	if (_vehicle_land_detected_sub.update(&land)) {
		_landed = land.landed || land.maybe_landed || land.ground_contact;
	}

	vehicle_angular_velocity_s av;

	if (_vehicle_angular_velocity_sub.update(&av)) {
		const float dt = math::constrain((av.timestamp_sample - _last_sample) * 1e-6f, 1e-4f, 0.02f);

		if (_last_sample != 0) {
			_dt_sum += dt;

			if (++_dt_samples >= 250) {
				const float fs = _dt_samples / _dt_sum;
				_dt_sum = 0.f;
				_dt_samples = 0;

				if (_rls.sampleRate() <= 0.f) {
					configure(fs);   // once; a later rate change only shows up in status
				}
			}
		}

		_last_sample = av.timestamp_sample;

		if (_rls.sampleRate() > 0.f) {
			// filter every sample so the filters are settled when the estimator starts
			RotorEffectivenessRls::Vec u_rot, u_thr;

			for (int i = 0; i < N; i++) {
				const float a = _act[i].update(_u(i));
				u_rot(i) = _lp_dgyro[i].update(_lp_gyro[i].apply(a));
				u_thr(i) = _lp_accel[i].apply(a);
			}

			Vector3f omega_f;

			for (int k = 0; k < 3; k++) { omega_f(k) = _lp_omega[k].update(av.xyz[k]); }

			// estimate only in free flight: ground contact breaks the model, and the first second
			// after liftoff still has it
			const hrt_abstime now_s = av.timestamp_sample;

			// the land detector reports "not landed" while the rotors spin up on the ground, so
			// also require some height above the takeoff point
			const bool clear_of_ground = PX4_ISFINITE(_z_ground) && (_z_ground - _z) > 0.5f;

			if (!_armed || _landed || !clear_of_ground) {
				_airborne_since = 0;

			} else if (_airborne_since == 0) {
				_airborne_since = now_s;
			}

			const bool active = _airborne_since != 0 && (now_s - _airborne_since) > 1_s;

			if (active && !_active) {
				_rls.reset();
			}

			_active = active;

			bool reset = false;

			if (_active) {
				const float v_bz = _q.rotateVectorInverse(_v_ned)(2);
				reset = _rls.update(u_rot, u_thr, Vector3f(av.xyz_derivative), omega_f, _a_z, v_bz);
			}

			const hrt_abstime now = hrt_absolute_time();

			if (reset || now - _last_publish >= 20_ms) {
				rotor_effectiveness_s out{};
				out.timestamp_sample = av.timestamp_sample;

				for (int i = 0; i < N; i++) {
					out.effectiveness[i] = _rls.eta()(i);
					out.variance[i] = _rls.variance(i);
				}

				out.innovation_test_ratio = _rls.nis();
				out.reset_count = static_cast<uint16_t>(_rls.resets());
				out.active = _active;
				out.timestamp = now;
				_rotor_effectiveness_pub.publish(out);
				_last_publish = now;
			}

			if (reset) {
				PX4_WARN("rotor effectiveness change detected, eta [%.2f %.2f %.2f %.2f]",
					 (double)_rls.eta()(0), (double)_rls.eta()(1), (double)_rls.eta()(2), (double)_rls.eta()(3));
			}
		}
	}

	perf_end(_loop_perf);
}

int RotorEffectivenessEstimator::print_status()
{
	PX4_INFO("%s, %.0f Hz, eta [%.3f %.3f %.3f %.3f], NIS %.1f, resets %d", _active ? "active" : "idle",
		 (double)_rls.sampleRate(), (double)_rls.eta()(0), (double)_rls.eta()(1), (double)_rls.eta()(2),
		 (double)_rls.eta()(3), (double)_rls.nis(), _rls.resets());
	perf_print_counter(_loop_perf);
	return 0;
}

int RotorEffectivenessEstimator::task_spawn(int argc, char *argv[])
{
	RotorEffectivenessEstimator *instance = new RotorEffectivenessEstimator();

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

int RotorEffectivenessEstimator::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int RotorEffectivenessEstimator::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Online estimate of each rotor's effectiveness (quad X) by recursive least squares on the
angular acceleration and the body-z specific force, with a change detector that resets the
covariance when a new fault appears. Publishes rotor_effectiveness. Read-only: it does not
change the control.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("rotor_effectiveness_estimator", "estimator");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int rotor_effectiveness_estimator_main(int argc, char *argv[])
{
	return ModuleBase::main(RotorEffectivenessEstimator::desc, argc, argv);
}
