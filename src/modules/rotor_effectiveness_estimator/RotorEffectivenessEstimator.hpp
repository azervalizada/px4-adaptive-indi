/**
 * @file RotorEffectivenessEstimator.hpp
 *
 * Online per-rotor effectiveness estimation for a quad X, published on rotor_effectiveness.
 * Runs alongside any rate controller (it only reads), see RotorEffectivenessRls.hpp.
 */
#pragma once

#include "RotorEffectivenessRls.hpp"

#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/mathlib/math/filter/LowPassFilter2p.hpp>
#include <lib/matrix/matrix/math.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/rotor_effectiveness.h>
#include <uORB/topics/vehicle_acceleration.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>

using namespace time_literals;

class RotorEffectivenessEstimator : public ModuleBase, public ModuleParams, public px4::WorkItem
{
public:
	static Descriptor desc;

	RotorEffectivenessEstimator();
	~RotorEffectivenessEstimator() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();
	int print_status() override;

private:
	static constexpr int N = RotorEffectivenessRls::N;

	void Run() override;
	void configure(float fs);
	void resetFilters();
	float paramSignature();
	float _param_signature{0.f};

	RotorEffectivenessRls _rls;

	uORB::SubscriptionCallbackWorkItem _vehicle_angular_velocity_sub{this, ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _actuator_motors_sub{ORB_ID(actuator_motors)};
	uORB::Subscription _vehicle_acceleration_sub{ORB_ID(vehicle_acceleration)};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _vehicle_control_mode_sub{ORB_ID(vehicle_control_mode)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::Publication<rotor_effectiveness_s> _rotor_effectiveness_pub{ORB_ID(rotor_effectiveness)};

	// latest inputs (zero-order hold)
	RotorEffectivenessRls::Vec _u{};
	float _a_z{0.f};
	matrix::Quatf _q{1.f, 0.f, 0.f, 0.f};
	matrix::Vector3f _v_ned{};
	bool _armed{false};
	bool _landed{true};
	bool _active{false};
	hrt_abstime _airborne_since{0};
	float _z{0.f};
	float _z_ground{NAN};   ///< local z at arming

	// synchronous filters: actuator model, then the gyro chain (rotation rows) or the accel filter (thrust row)
	AlphaFilter<float> _act[N] {};
	math::LowPassFilter2p<float> _lp_gyro[N] {};
	AlphaFilter<float> _lp_dgyro[N] {};
	math::LowPassFilter2p<float> _lp_accel[N] {};
	AlphaFilter<float> _lp_omega[3] {};

	hrt_abstime _last_sample{0};
	float _dt_sum{0.f};
	int _dt_samples{0};
	hrt_abstime _last_publish{0};

	perf_counter_t _loop_perf;

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::REE_B_ROLL>) _param_b_roll,
		(ParamFloat<px4::params::REE_B_PITCH>) _param_b_pitch,
		(ParamFloat<px4::params::REE_B_YAW>) _param_b_yaw,
		(ParamFloat<px4::params::REE_K_THR>) _param_k_thr,
		(ParamFloat<px4::params::REE_DRAG_Z>) _param_drag_z,
		(ParamFloat<px4::params::REE_DAMP>) _param_damp,
		(ParamFloat<px4::params::REE_SIG_ALPHA>) _param_sig_alpha,
		(ParamFloat<px4::params::REE_SIG_ACC>) _param_sig_acc,
		(ParamFloat<px4::params::REE_FORGET>) _param_forget,
		(ParamFloat<px4::params::REE_NIS_THR>) _param_nis_thr,
		(ParamFloat<px4::params::REE_ACT_TAU>) _param_act_tau,
		(ParamFloat<px4::params::IMU_GYRO_CUTOFF>) _param_imu_gyro_cutoff,
		(ParamFloat<px4::params::IMU_DGYRO_CUTOFF>) _param_imu_dgyro_cutoff,
		(ParamFloat<px4::params::IMU_ACCEL_CUTOFF>) _param_imu_accel_cutoff
	)
};
