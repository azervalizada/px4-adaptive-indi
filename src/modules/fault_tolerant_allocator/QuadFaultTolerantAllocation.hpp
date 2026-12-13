/**
 * @file QuadFaultTolerantAllocation.hpp
 *
 * Control allocation for a quad X that knows each rotor's effectiveness eta and gives up yaw
 * before thrust.
 *
 * Work in effective thrusts T_i = eta_i u_i (units of motor command), with 0 <= T_i <= eta_i.
 * Roll, pitch, yaw and collective are four linear combinations of the T_i (PX4 motor order):
 *
 *   R = -T1 + T2 + T3 - T4,   P = T1 - T2 + T3 - T4,   Y = T1 + T2 - T3 - T4,   S = T1 + T2 + T3 + T4
 *
 * so T = A^T [R P Y S] / 4. Priorities, highest first:
 *   1. roll and pitch (attitude, hence position)
 *   2. collective thrust (altitude)
 *   3. yaw
 * PX4's sequential desaturation instead reduces thrust before it touches yaw, and assumes
 * every rotor is healthy. With one weak rotor that makes the vehicle sink although enough
 * thrust is available once yaw is let go (the vehicle then spins).
 *
 * For fixed R, P, S each motor bound gives an interval for Y; their intersection is the
 * feasible yaw range. If it is empty at the requested S, S is reduced to the largest
 * feasible value (the infeasibility g(S) = max lower - min upper is convex in S). If no S
 * works, roll and pitch are scaled down.
 */
#pragma once

#include <math.h>

class QuadFaultTolerantAllocation
{
public:
	static constexpr int N = 4;

	struct Result {
		float u[N];                 ///< motor commands [0, 1]
		float r, p, y, s;           ///< allocated R, P, Y, S (same units as the request)
		bool yaw_reduced;
		bool thrust_reduced;
		bool roll_pitch_reduced;
	};

	/**
	 * @param R,P,Y,S  requested roll, pitch, yaw, collective in effective-thrust units
	 * @param eta      rotor effectiveness, clamped to [0, 1.2]; 0 is a dead rotor
	 */
	static Result allocate(float R, float P, float Y, float S, const float eta_in[N])
	{
		float eta[N];

		for (int i = 0; i < N; i++) {
			eta[i] = fminf(fmaxf(eta_in[i], 0.f), 1.2f);
		}

		Result res{};
		res.r = R;
		res.p = P;
		S = fmaxf(S, 0.f);

		float lo, hi;
		float s_alloc = S;

		if (!yawInterval(R, P, S, eta, lo, hi)) {
			res.thrust_reduced = true;
			float s_best = 0.f;

			if (!bestThrust(R, P, S, eta, s_best)) {
				// even the best thrust leaves no yaw range: scale roll and pitch
				res.roll_pitch_reduced = true;
				float k_lo = 0.f, k_hi = 1.f;

				for (int it = 0; it < 30; it++) {
					const float k = 0.5f * (k_lo + k_hi);
					float s_k;

					if (bestThrust(k * R, k * P, S, eta, s_k)) { k_lo = k; } else { k_hi = k; }
				}

				res.r = k_lo * R;
				res.p = k_lo * P;
				bestThrust(res.r, res.p, S, eta, s_best);
			}

			s_alloc = s_best;
			yawInterval(res.r, res.p, s_alloc, eta, lo, hi);
		}

		res.s = s_alloc;
		res.y = fminf(fmaxf(Y, lo), hi);
		res.yaw_reduced = fabsf(res.y - Y) > 1e-5f;

		static constexpr float a[4][N] = {{-1.f, 1.f, 1.f, -1.f}, {1.f, -1.f, 1.f, -1.f}, {1.f, 1.f, -1.f, -1.f}, {1.f, 1.f, 1.f, 1.f}};

		for (int i = 0; i < N; i++) {
			const float T = (a[0][i] * res.r + a[1][i] * res.p + a[2][i] * res.y + a[3][i] * res.s) / 4.f;
			res.u[i] = eta[i] > 1e-3f ? fminf(fmaxf(T / eta[i], 0.f), 1.f) : 0.f;
		}

		return res;
	}

private:
	// feasible yaw interval for given R, P, S; false if empty
	static bool yawInterval(float R, float P, float S, const float eta[N], float &lo, float &hi)
	{
		static constexpr float ar[N] = {-1.f, 1.f, 1.f, -1.f}, ap[N] = {1.f, -1.f, 1.f, -1.f}, ay[N] = {1.f, 1.f, -1.f, -1.f};
		lo = -INFINITY;
		hi = INFINITY;

		for (int i = 0; i < N; i++) {
			const float c = ar[i] * R + ap[i] * P + S;     // 4 T_i = c + ay_i Y, need 0 <= 4 T_i <= 4 eta_i
			const float l = ay[i] > 0.f ? -c : c - 4.f * eta[i];
			const float h = ay[i] > 0.f ? 4.f * eta[i] - c : c;
			lo = fmaxf(lo, l);
			hi = fminf(hi, h);
		}

		return lo <= hi + 1e-6f;
	}

	static float infeasibility(float R, float P, float S, const float eta[N])
	{
		float lo, hi;
		yawInterval(R, P, S, eta, lo, hi);
		return lo - hi;
	}

	// largest S' in [0, S] with a non-empty yaw interval; false if there is none
	static bool bestThrust(float R, float P, float S, const float eta[N], float &s_out)
	{
		// the infeasibility is convex in S: find its minimum on [0, S] (ternary search) ...
		float a = 0.f, b = S;

		for (int it = 0; it < 40; it++) {
			const float m1 = a + (b - a) / 3.f, m2 = b - (b - a) / 3.f;

			if (infeasibility(R, P, m1, eta) < infeasibility(R, P, m2, eta)) { b = m2; } else { a = m1; }
		}

		const float s_min = 0.5f * (a + b);

		if (infeasibility(R, P, s_min, eta) > 1e-6f) {
			s_out = s_min;
			return false;
		}

		// ... then the largest feasible S between that minimum and the request (bisection)
		float f = s_min, nf = S;

		for (int it = 0; it < 30; it++) {
			const float m = 0.5f * (f + nf);

			if (infeasibility(R, P, m, eta) <= 1e-6f) { f = m; } else { nf = m; }
		}

		s_out = f;
		return true;
	}
};
