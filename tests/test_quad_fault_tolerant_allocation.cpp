// Host test of QuadFaultTolerantAllocation.
//
//   g++ -std=c++17 -O2 -I src/modules/fault_tolerant_allocator \
//       tests/test_quad_fault_tolerant_allocation.cpp -o /tmp/test_fta && /tmp/test_fta
#include "QuadFaultTolerantAllocation.hpp"

#include <cmath>
#include <cstdio>

using FTA = QuadFaultTolerantAllocation;
static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); failures++; } \
	else { std::printf("ok:   " __VA_ARGS__); std::printf("\n"); } } while (0)

// what the vehicle actually produces with true effectiveness eta
static void produced(const FTA::Result &r, const float eta[4], float &R, float &P, float &Y, float &S)
{
	float T[4];

	for (int i = 0; i < 4; i++) { T[i] = eta[i] * r.u[i]; }

	R = -T[0] + T[1] + T[2] - T[3];
	P = T[0] - T[1] + T[2] - T[3];
	Y = T[0] + T[1] - T[2] - T[3];
	S = T[0] + T[1] + T[2] + T[3];
}

int main()
{
	const float hover = 4.f * 0.496f;   // collective for hover in SIH quadx
	float R, P, Y, S;

	{
		const float eta[4] {1, 1, 1, 1};
		const FTA::Result r = FTA::allocate(0.f, 0.f, 0.f, hover, eta);
		produced(r, eta, R, P, Y, S);
		CHECK(fabsf(r.u[0] - 0.496f) < 1e-4f && fabsf(r.u[3] - 0.496f) < 1e-4f, "healthy hover: all motors at 0.496 (%.3f)", r.u[0]);
		CHECK(!r.yaw_reduced && !r.thrust_reduced, "healthy hover: nothing reduced");
	}
	{
		const float eta[4] {1, 1, 1, 1};
		const FTA::Result r = FTA::allocate(0.3f, -0.2f, 0.4f, hover, eta);
		produced(r, eta, R, P, Y, S);
		CHECK(fabsf(R - 0.3f) < 1e-4f && fabsf(P + 0.2f) < 1e-4f && fabsf(Y - 0.4f) < 1e-4f && fabsf(S - hover) < 1e-4f,
		      "healthy, moderate torques: allocated exactly");
	}
	{
		const float eta[4] {0.3f, 1, 1, 1};
		const FTA::Result r = FTA::allocate(0.f, 0.f, 0.f, hover, eta);
		produced(r, eta, R, P, Y, S);
		CHECK(fabsf(R) < 1e-4f && fabsf(P) < 1e-4f, "rotor 1 at 0.3: roll and pitch balanced (R %.4f, P %.4f)", R, P);
		CHECK(fabsf(S - hover) < 1e-3f && !r.thrust_reduced, "rotor 1 at 0.3: full hover thrust kept (S %.3f of %.3f)", S, hover);
		CHECK(r.yaw_reduced && Y < 0.f, "rotor 1 at 0.3: yaw given up instead (Y %.3f)", Y);
		CHECK(r.u[0] <= 1.f && r.u[0] > 0.99f, "rotor 1 at 0.3: weak rotor at full command (%.3f)", r.u[0]);
	}
	{
		const float eta[4] {0.f, 1, 1, 1};
		const FTA::Result r = FTA::allocate(0.f, 0.f, 0.f, hover, eta);
		produced(r, eta, R, P, Y, S);
		CHECK(fabsf(R) < 1e-3f && fabsf(P) < 1e-3f && fabsf(S - hover) < 0.05f,
		      "rotor 1 dead: balanced, thrust %.3f of %.3f (diagonal rotor off, the other pair carries it)", S, hover);
	}
	{
		const float eta[4] {0.3f, 1, 1, 1};
		const FTA::Result r = FTA::allocate(0.f, 0.f, 0.f, 3.5f, eta);
		produced(r, eta, R, P, Y, S);
		CHECK(r.thrust_reduced && fabsf(R) < 1e-3f && fabsf(P) < 1e-3f && S < 3.5f,
		      "rotor 1 at 0.3, thrust request beyond reach: thrust reduced to %.3f, attitude kept", S);
	}
	{
		const float eta[4] {0.3f, 1, 1, 1};
		const FTA::Result r = FTA::allocate(3.f, 3.f, 0.f, hover, eta);
		produced(r, eta, R, P, Y, S);
		CHECK(r.roll_pitch_reduced && fabsf(R - r.r) < 1e-3f && fabsf(P - r.p) < 1e-3f,
		      "infeasible roll/pitch: scaled to R %.3f P %.3f and produced as allocated", r.r, r.p);
	}
	std::printf(failures ? "\n%d check(s) failed\n" : "\nall checks passed\n", failures);
	return failures ? 1 : 0;
}
