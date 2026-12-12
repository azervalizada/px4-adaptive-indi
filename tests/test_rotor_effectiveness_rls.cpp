// Host test of RotorEffectivenessRls (no PX4 runtime needed, only its matrix library).
//
//   g++ -std=c++17 -O2 -I PX4-Autopilot/src/lib -I PX4-Autopilot/platforms/common/include \
//       -I PX4-Autopilot/build/px4_sitl_default -I src/modules/rotor_effectiveness_estimator \
//       tests/test_rotor_effectiveness_rls.cpp -o /tmp/test_rls && /tmp/test_rls
//
// Synthetic hover data from the estimator's own measurement model with noise, a fault on
// one motor halfway through. Checks the estimate before and after, the time to converge,
// and that the change detector fires once, at the fault.
#include "RotorEffectivenessRls.hpp"

#include <cmath>
#include <cstdio>
#include <random>

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); failures++; } \
	else { std::printf("ok:   " __VA_ARGS__); std::printf("\n"); } } while (0)

using Vec = RotorEffectivenessRls::Vec;

struct Sim {
	RotorEffectivenessRls::Config c{};
	float eta[4] {1.f, 1.f, 1.f, 1.f};

	// motor commands that hold hover with the given eta: equal thrust per rotor
	void hover_commands(Vec &u, float g = 9.81f) const
	{
		for (int i = 0; i < 4; i++) { u(i) = g / (4.f * c.k_thrust * eta[i]); }
	}

	void measure(const Vec &u, matrix::Vector3f &alpha, float &a_z) const
	{
		static const float s[3][4] = {{-1, 1, 1, -1}, {1, -1, 1, -1}, {1, 1, -1, -1}};
		const float b[3] = {c.b_roll, c.b_pitch, c.b_yaw};

		for (int k = 0; k < 3; k++) {
			alpha(k) = 0.f;

			for (int i = 0; i < 4; i++) { alpha(k) += s[k][i] * b[k] * u(i) * eta[i]; }
		}

		a_z = 0.f;

		for (int i = 0; i < 4; i++) { a_z -= c.k_thrust * u(i) * eta[i]; }
	}
};

int main()
{
	const float fs = 250.f;
	Sim sim;
	RotorEffectivenessRls rls;
	rls.configure(sim.c, fs);

	std::mt19937 rng(1);
	std::normal_distribution<float> n_alpha(0.f, 0.5f), n_acc(0.f, 0.2f), n_u(0.f, 0.01f);

	const int n_fault = int(10 * fs), n_end = int(20 * fs);
	int reset_at = -1, resets = 0, t_conv = -1;
	float pre[4] {}, post[4] {};
	int n_pre = 0, n_post = 0;

	for (int n = 0; n < n_end; n++) {
		if (n == n_fault) { sim.eta[0] = 0.5f; }

		Vec u;
		// after the fault the controller needs some time to rebalance: blend towards the new trim
		Sim trim = sim;

		if (n >= n_fault && n < n_fault + int(0.3f * fs)) { trim.eta[0] = 1.f; }

		trim.hover_commands(u);

		for (int i = 0; i < 4; i++) { u(i) += n_u(rng); }

		matrix::Vector3f alpha;
		float a_z;
		sim.measure(u, alpha, a_z);

		for (int k = 0; k < 3; k++) { alpha(k) += n_alpha(rng); }

		a_z += n_acc(rng);

		if (rls.update(u, u, alpha, matrix::Vector3f{}, a_z, 0.f)) {
			resets++;

			if (reset_at < 0) { reset_at = n; }
		}

		if (n > n_fault && t_conv < 0 && std::fabs(rls.eta()(0) - 0.5f) < 0.05f) { t_conv = n - n_fault; }

		if (n > n_fault - int(5 * fs) && n < n_fault) { for (int i = 0; i < 4; i++) { pre[i] += rls.eta()(i); } n_pre++; }

		if (n > n_fault + int(2 * fs)) { for (int i = 0; i < 4; i++) { post[i] += rls.eta()(i); } n_post++; }
	}

	for (int i = 0; i < 4; i++) { pre[i] /= n_pre; post[i] /= n_post; }

	std::printf("pre  eta %.3f %.3f %.3f %.3f\npost eta %.3f %.3f %.3f %.3f\n", pre[0], pre[1], pre[2], pre[3],
		    post[0], post[1], post[2], post[3]);

	for (int i = 0; i < 4; i++) { CHECK(std::fabs(pre[i] - 1.f) < 0.02f, "healthy motor %d estimated %.3f before the fault", i + 1, pre[i]); }

	CHECK(std::fabs(post[0] - 0.5f) < 0.02f, "faulty motor estimated %.3f (true 0.5)", post[0]);

	for (int i = 1; i < 4; i++) { CHECK(std::fabs(post[i] - 1.f) < 0.02f, "healthy motor %d estimated %.3f after the fault", i + 1, post[i]); }

	CHECK(resets == 1, "change detector fired %d time(s), expected 1", resets);
	CHECK(reset_at >= n_fault && reset_at < n_fault + int(0.3f * fs), "reset %.3f s after the fault",
	      (reset_at - n_fault) / fs);
	CHECK(t_conv >= 0 && t_conv < int(0.5f * fs), "within 0.05 of the truth %.3f s after the fault", t_conv / fs);

	std::printf(failures ? "\n%d check(s) failed\n" : "\nall checks passed\n", failures);
	return failures ? 1 : 0;
}
