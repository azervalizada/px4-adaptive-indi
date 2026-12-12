/**
 * @file RotorEffectivenessRls.hpp
 *
 * Recursive least squares estimate of per-rotor effectiveness eta (quad X, PX4 motor order).
 *
 * Measurement model, per sample, all signals synchronously filtered:
 *
 *   alpha_k - D omega_k  = sum_i s_k,i b_k u_i eta_i     k = roll, pitch, yaw  [rad/s^2]
 *   a_z + c_d v_bz       = sum_i -k_T u_i eta_i                                [m/s^2]
 *
 * u: motor commands, alpha: angular acceleration, a_z: body-z specific force, v_bz: velocity
 * along body z (vertical drag). In hover these four equations determine the four eta, so the
 * estimate does not depend on extra excitation.
 *
 * Multi-output RLS with exponential forgetting, rows weighted by their noise level. A change
 * detector on the low-passed normalized innovation squared (NIS) resets the covariance when
 * the model stops fitting, e.g. at a new fault, so the estimate moves to the new value within
 * about 0.1 s instead of averaging old and new behaviour.
 *
 * Reference implementation: scripts/rls_reference.py (same algorithm and defaults).
 */
#pragma once

#include <matrix/matrix/math.hpp>

class RotorEffectivenessRls
{
public:
	static constexpr int N = 4;
	using Vec = matrix::Vector<float, N>;
	using Mat = matrix::SquareMatrix<float, N>;

	struct Config {
		float b_roll{41.6f};     ///< rad/s^2 per unit command
		float b_pitch{42.2f};
		float b_yaw{3.4f};
		float k_thrust{5.f};     ///< m/s^2 per unit command
		float drag_z{1.f};       ///< 1/s, vertical drag per unit mass
		float damping{-0.9f};    ///< 1/s, angular rate damping
		float sig_alpha{0.5f};   ///< rad/s^2
		float sig_acc{0.2f};     ///< m/s^2
		float forget{0.998f};
		float p0{0.05f};
		float p_max{0.5f};
		float nis_tau{0.1f};     ///< s
		float nis_thr{20.f};
		float reset_hold{0.05f}; ///< s above threshold before a reset
		float reset_holdoff{1.f};///< s without resets after one
	};

	void configure(const Config &c, float fs)
	{
		_c = c;
		_fs = fs;
		static constexpr float sign[3][N] = {{-1.f, 1.f, 1.f, -1.f},   // roll
			{1.f, -1.f, 1.f, -1.f},    // pitch
			{1.f, 1.f, -1.f, -1.f}
		};  // yaw
		const float b[3] = {c.b_roll, c.b_pitch, c.b_yaw};

		for (int i = 0; i < N; i++) {
			for (int k = 0; k < 3; k++) {
				_B(k, i) = sign[k][i] * b[k];
			}

			_B(3, i) = -c.k_thrust;
		}

		_w(0) = _w(1) = _w(2) = 1.f / c.sig_alpha;
		_w(3) = 1.f / c.sig_acc;
		const float dt = 1.f / fs;
		_a_nis = dt / (c.nis_tau + dt);
		reset();
	}

	void reset()
	{
		_eta.setAll(1.f);
		_P.setIdentity();
		_P *= _c.p0;
		_nis_f = 4.f;
		_above = 0;
		_holdoff = 0;
		_resets = 0;
	}

	/**
	 * @param u_rot  motor commands filtered like the angular acceleration
	 * @param u_thr  motor commands filtered like the specific force
	 * @param alpha  angular acceleration [rad/s^2]
	 * @param omega  body rates, filtered like alpha [rad/s]
	 * @param a_z    body-z specific force [m/s^2]
	 * @param v_bz   velocity along body z [m/s]
	 * @return true if the change detector reset the covariance in this step
	 */
	bool update(const Vec &u_rot, const Vec &u_thr, const matrix::Vector3f &alpha, const matrix::Vector3f &omega,
		    float a_z, float v_bz)
	{
		Vec y;

		for (int k = 0; k < 3; k++) {
			y(k) = (alpha(k) - _c.damping * omega(k)) * _w(k);
		}

		y(3) = (a_z + _c.drag_z * v_bz) * _w(3);

		Mat H;

		for (int k = 0; k < N; k++) {
			for (int i = 0; i < N; i++) {
				H(k, i) = _B(k, i) * (k < 3 ? u_rot(i) : u_thr(i)) * _w(k);
			}
		}

		const Vec e = y - H * _eta;
		Mat S = H * _P * H.transpose();

		for (int k = 0; k < N; k++) {
			S(k, k) += _c.forget;
		}

		Mat S_inv;

		if (!matrix::inv(S, S_inv)) {
			return false;
		}

		const Mat K = _P * H.transpose() * S_inv;
		_eta += K * e;

		for (int i = 0; i < N; i++) {
			_eta(i) = math_constrain(_eta(i), 0.f, 1.5f);
		}

		_P = (_P - K * H * _P) / _c.forget;
		_P = 0.5f * (_P + _P.transpose());

		float d = 0.f;

		for (int i = 0; i < N; i++) { d = _P(i, i) > d ? _P(i, i) : d; }

		if (d > _c.p_max) {
			_P *= _c.p_max / d;
		}

		// change detector
		const float nis = e.dot(S_inv * e);
		_nis_f += _a_nis * (nis - _nis_f);

		if (_holdoff > 0) {
			_holdoff--;

		} else if (_nis_f > _c.nis_thr) {
			if (++_above >= static_cast<int>(_c.reset_hold * _fs)) {
				_P.setIdentity();
				_P *= 10.f * _c.p0;
				_resets++;
				_above = 0;
				_holdoff = static_cast<int>(_c.reset_holdoff * _fs);
				return true;
			}

		} else {
			_above = 0;
		}

		return false;
	}

	const Vec &eta() const { return _eta; }
	float variance(int i) const { return _P(i, i); }
	float nis() const { return _nis_f; }
	int resets() const { return _resets; }
	float sampleRate() const { return _fs; }

private:
	static float math_constrain(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

	Config _c{};
	float _fs{0.f};
	Mat _B{};
	Vec _w{};
	Vec _eta{};
	Mat _P{};
	float _a_nis{0.f};
	float _nis_f{4.f};
	int _above{0};
	int _holdoff{0};
	int _resets{0};
};
