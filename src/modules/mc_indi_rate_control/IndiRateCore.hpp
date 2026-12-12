/**
 * @file IndiRateCore.hpp
 *
 * Incremental Nonlinear Dynamic Inversion (INDI) for the angular-rate loop, at torque level.
 *
 *   tau_cmd = tau_f + G^-1 (alpha_ref - alpha_f),   alpha_ref = K (omega_sp - omega)
 *
 * alpha_f is PX4's angular acceleration (vehicle_angular_velocity.xyz_derivative): the
 * derivative of the gyro after the IMU_GYRO_CUTOFF 2nd-order low-pass, filtered again with
 * the IMU_DGYRO_CUTOFF 1st-order low-pass. tau_f is the torque that was actually applied,
 * passed through an actuator model and through the same two filters, so that both sides
 * of the increment are delayed alike ("synchronous filtering").
 *
 * Yaw has an optional extra low-pass on both alpha_f and tau_f (same filter on both sides,
 * so the increment stays synchronous): with PX4's normalized yaw torque the effectiveness is
 * small, and G^-1 would otherwise turn angular-acceleration noise into motor chatter.
 *
 * Units: tau is PX4's normalized torque [-1, 1]; G maps it to rad/s^2 per axis.
 * No PX4 dependencies beyond matrix and filters, so it can be unit tested on the host.
 */
#pragma once

#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/mathlib/math/filter/LowPassFilter2p.hpp>
#include <matrix/matrix/math.hpp>

class IndiRateCore
{
public:
	using Vector3f = matrix::Vector3f;

	void setGains(const Vector3f &k) { _k = k; }

	void setEffectiveness(const Vector3f &g)
	{
		for (int i = 0; i < 3; i++) {
			_g_inv(i) = (g(i) > 1e-3f) ? 1.f / g(i) : 0.f;
		}
	}

	/** Configure the filters for a loop rate fs [Hz]. Resets their state. */
	void configureFilters(float fs, float act_tau, float fc_gyro, float fc_dgyro, float fc_yaw = 0.f)
	{
		_yaw_lp_enabled = _lp_yaw_alpha.setCutoffFreq(fs, fc_yaw) && _lp_yaw_tau.setCutoffFreq(fs, fc_yaw);

		_fs = fs;

		for (int i = 0; i < 3; i++) {
			_act[i].setCutoffFreq(fs, act_tau > 1e-4f ? 1.f / (2.f * M_PI_F * act_tau) : fs);

			if (act_tau <= 1e-4f) { _act[i].setAlpha(1.f); }

			_lp_gyro[i].set_cutoff_frequency(fs, fc_gyro);

			if (!_lp_dgyro[i].setCutoffFreq(fs, fc_dgyro)) { _lp_dgyro[i].setAlpha(1.f); }
		}

		reset();
	}

	float sampleRate() const { return _fs; }

	void reset()
	{
		for (int i = 0; i < 3; i++) {
			_act[i].reset(0.f);
			_lp_gyro[i].reset(0.f);
			_lp_dgyro[i].reset(0.f);
		}

		_lp_yaw_alpha.reset(0.f);
		_lp_yaw_tau.reset(0.f);
		_tau_f.zero();
		_alpha_ref.zero();
	}

	/**
	 * One controller step.
	 * @param omega         measured body rates [rad/s]
	 * @param omega_sp      rate setpoint [rad/s]
	 * @param alpha_f       measured, filtered angular acceleration [rad/s^2]
	 * @param tau_applied   torque applied since the previous step (normalized)
	 * @return              torque command (normalized, not yet constrained)
	 */
	Vector3f update(const Vector3f &omega, const Vector3f &omega_sp, const Vector3f &alpha_f,
			const Vector3f &tau_applied)
	{
		for (int i = 0; i < 3; i++) {
			const float a = _act[i].update(tau_applied(i));
			_tau_f(i) = _lp_dgyro[i].update(_lp_gyro[i].apply(a));
		}

		Vector3f alpha_meas = alpha_f;

		if (_yaw_lp_enabled) {
			_tau_f(2) = _lp_yaw_tau.update(_tau_f(2));
			alpha_meas(2) = _lp_yaw_alpha.update(alpha_f(2));
		}

		_alpha_ref = _k.emult(omega_sp - omega);
		return _tau_f + _g_inv.emult(_alpha_ref - alpha_meas);
	}

	const Vector3f &tauFiltered() const { return _tau_f; }
	const Vector3f &alphaRef() const { return _alpha_ref; }

private:
	Vector3f _k{10.f, 10.f, 5.f};
	Vector3f _g_inv{0.01f, 0.01f, 0.1f};
	float _fs{0.f};

	AlphaFilter<float> _act[3] {};
	math::LowPassFilter2p<float> _lp_gyro[3] {};
	AlphaFilter<float> _lp_dgyro[3] {};
	AlphaFilter<float> _lp_yaw_alpha{};
	AlphaFilter<float> _lp_yaw_tau{};
	bool _yaw_lp_enabled{false};

	Vector3f _tau_f{};
	Vector3f _alpha_ref{};
};
