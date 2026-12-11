// test_interpolate.cpp
#include <stdexcept>
#include "test.h"
#include "env/rails.h"

// Two test cubics in time t (seconds), with their derivatives:
//   x(t) =  2 + 3t   - t^2  + 0.5t^3     x'(t) = 3   - 2t + 1.5t^2
//   y(t) = -1 + 0.5t + 2t^2 - 0.1t^3     y'(t) = 0.5 + 4t - 0.3t^2
static double cx(double t)  { return 2.0 + 3.0 * t - t * t + 0.5 * t * t * t; }
static double cxv(double t) { return 3.0 - 2.0 * t + 1.5 * t * t; }
static double cy(double t)  { return -1.0 + 0.5 * t + 2.0 * t * t - 0.1 * t * t * t; }
static double cyv(double t) { return 0.5 + 4.0 * t - 0.3 * t * t; }

static Sample cubicSample(double t) {
	return Sample{Vec3(cx(t), cy(t), 0.0), Vec3(cxv(t), cyv(t), 0.0)};
}

TEST(hermite_endpoints) {
	Sample a{Vec3(1.0, 2.0, 3.0), Vec3(4.0, 5.0, 6.0)};
	Sample b{Vec3(-7.0, 8.0, -9.0), Vec3(10.0, -11.0, 12.0)};
	double h = 300.0;
	
	// tau = 0 must return sample 0 exactly
	StateVector s0 = interpolate(a, b, h, 0.0);
	CHECK(s0.position.x() == 1.0 && s0.position.y() == 2.0 && s0.position.z() == 3.0);
	CHECK(s0.velocity.x() == 4.0 && s0.velocity.y() == 5.0 && s0.velocity.z() == 6.0);
	
	// tau = 1 returns sample 1 (to rounding)
	StateVector s1 = interpolate(a, b, h, 1.0);
	CHECK_NEAR(s1.position.x(), -7.0, 1e-9);
	CHECK_NEAR(s1.position.y(), 8.0, 1e-9);
	CHECK_NEAR(s1.position.z(), -9.0, 1e-9);
	CHECK_NEAR(s1.velocity.x(), 10.0, 1e-12);
	CHECK_NEAR(s1.velocity.y(), -11.0, 1e-12);
	CHECK_NEAR(s1.velocity.z(), 12.0, 1e-12);
}

TEST(hermite_cubic_exact) {
	// Hermite reproduces any cubic exactly, so samples taken from a cubic
	// must give back the cubic's own position and velocity at every tau.
	// This checks the weights, the h scaling, and the division by h together.
	double h = 10.0;
	Sample a = cubicSample(0.0);
	Sample b = cubicSample(h);
	
	for(double tau : {0.1, 0.3, 0.5, 0.75, 0.9}) {
		double t = tau * h;
		StateVector s = interpolate(a, b, h, tau);
		CHECK_NEAR(s.position.x(), cx(t), 1e-9);
		CHECK_NEAR(s.position.y(), cy(t), 1e-9);
		CHECK_NEAR(s.velocity.x(), cxv(t), 1e-9);
		CHECK_NEAR(s.velocity.y(), cyv(t), 1e-9);
	}
}

TEST(hermite_cubic_offset) {
	// Same cubic, but the interval starts at t = 4 instead of 0 and h = 2.5,
	// so a mistake that only works when the interval starts at 0 shows up
	double t0 = 4.0;
	double h = 2.5;
	Sample a = cubicSample(t0);
	Sample b = cubicSample(t0 + h);
	
	StateVector s = interpolate(a, b, h, 0.4);
	double t = t0 + 0.4 * h;
	CHECK_NEAR(s.position.x(), cx(t), 1e-9);
	CHECK_NEAR(s.position.y(), cy(t), 1e-9);
	CHECK_NEAR(s.velocity.x(), cxv(t), 1e-9);
	CHECK_NEAR(s.velocity.y(), cyv(t), 1e-9);
}

TEST(hermite_linear_motion) {
	// Constant velocity: the result is a straight line and the velocity never changes
	Vec3 p0(100.0, -50.0, 7.0);
	Vec3 v(3.0, -2.0, 0.5);
	double h = 60.0;
	Sample a{p0, v};
	Sample b{p0 + h * v, v};
	
	for(double tau : {0.0, 0.25, 0.5, 0.8}) {
		StateVector s = interpolate(a, b, h, tau);
		CHECK_NEAR(s.position.x(), 100.0 + 3.0 * tau * h, 1e-9);
		CHECK_NEAR(s.position.y(), -50.0 - 2.0 * tau * h, 1e-9);
		CHECK_NEAR(s.position.z(), 7.0 + 0.5 * tau * h, 1e-9);
		CHECK_NEAR(s.velocity.x(), 3.0, 1e-12);
		CHECK_NEAR(s.velocity.y(), -2.0, 1e-12);
		CHECK_NEAR(s.velocity.z(), 0.5, 1e-12);
	}
}

TEST(hermite_bad_h_throws) {
	Sample a{Vec3(), Vec3()};
	Sample b{Vec3(), Vec3()};
	
	bool zero = false, negative = false;
	try { interpolate(a, b, 0.0, 0.5); } catch (const std::invalid_argument& e) { zero = true; }
	try { interpolate(a, b, -1.0, 0.5); } catch (const std::invalid_argument& e) { negative = true; }
	
	CHECK(zero);
	CHECK(negative);
}