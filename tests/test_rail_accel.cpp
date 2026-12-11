// test_rail_accel.cpp - body accelerations from the rails
//
// Expects these on Rail (rename here if yours differ):
//   void lookupAllWithAccelStep(std::vector<StateVector>& states, std::vector<Vec3>& accel, long long step, double frac) const;
//   void lookupAllWithAccelTime(std::vector<StateVector>& states, std::vector<Vec3>& accel, double t) const;
//   Vec3 accelerationTime(int body, double t) const;
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>
#include "test.h"
#include "core/constants.h"
#include "env/gravity.h"
#include "env/integrators.h"
#include "env/rails.h"
#include "env/system_loader.h"
#include "env/solar_system.h"
#include "rail_fixture.h"

static SolarSystem freshSystem() {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	return s;
}

// Acceleration slot of the gravitation() derivative, as plain vectors
static std::vector<Vec3> trueAccel(const SolarSystem& s, const std::vector<StateVector>& states) {
	std::vector<StateVector> d = gravitation(s, states);
	std::vector<Vec3> a(d.size());
	for(size_t i = 0; i < d.size(); i++) a[i] = d[i].velocity;
	return a;
}

// ------------------------------------------------------------ exactness

TEST(accel_exact_at_common_sample_forward) {
	// Step 2048 is a sample of every track (largest stride is 1024), so the rail
	// states are bit for bit what the build integrated, and so is the gravity
	Rail& r = j2000Rail();
	SolarSystem s = freshSystem();

	const long long target = 2048;
	for(long long k = 0; k < target; k++) {
		s.setStates(yoshida4(s, s.getStates(), s.dt));
	}

	std::vector<StateVector> states;
	std::vector<Vec3> accel;
	r.lookupAllWithAccelStep(states, accel, target, 0.0);
	std::vector<Vec3> expected = trueAccel(s, s.getStates());

	for(size_t i = 0; i < accel.size(); i++) {
		CHECK(sameVec(accel[i], expected[i]));
	}
}

TEST(accel_exact_at_common_sample_backward) {
	// Same check on the backward half, integrated the way build() does it
	Rail& r = j2000Rail();
	SolarSystem s = freshSystem();

	const long long target = -1024;
	std::vector<StateVector> local = s.getStates();
	for(long long k = 0; k > target; k--) {
		local = yoshida4(s, local, -s.dt);
	}

	std::vector<StateVector> states;
	std::vector<Vec3> accel;
	r.lookupAllWithAccelStep(states, accel, target, 0.0);
	std::vector<Vec3> expected = trueAccel(s, local);

	for(size_t i = 0; i < accel.size(); i++) {
		CHECK(sameVec(accel[i], expected[i]));
	}
}

TEST(accel_states_match_lookup_all) {
	// The states it hands back are the same ones lookupAllStep gives
	Rail& r = j2000Rail();

	std::vector<StateVector> states, plain;
	std::vector<Vec3> accel;
	r.lookupAllWithAccelStep(states, accel, 12345, 0.3);
	r.lookupAllStep(plain, 12345, 0.3);

	CHECK(states.size() == plain.size());
	for(size_t i = 0; i < plain.size(); i++) {
		CHECK(sameVec(states[i].position, plain[i].position));
		CHECK(sameVec(states[i].velocity, plain[i].velocity));
	}
}

// ------------------------------------------------------------ accuracy

TEST(accel_between_samples) {
	// Compare every step of a direct run against the rail. Most of these steps
	// are between samples for most bodies, so this measures interpolation error.
	// Reference maxima measured Dec 2026 (eps = 1 m, dt = 75 s) over 30 days:
	//   Phobos 1.5e-7, Deimos 1.8e-8, Galileans ~2e-9, Moon 1.4e-9,
	//   Earth 2.7e-11, Sun 1.1e-12 (relative)
	Rail& r = j2000Rail();
	SolarSystem s = freshSystem();

	const int sun = s.indexOf(10);
	const int earth = s.indexOf(399);
	const int moon = s.indexOf(301);

	double worstAll = 0.0, worstSun = 0.0, worstEarth = 0.0, worstMoon = 0.0;
	std::vector<StateVector> states;
	std::vector<Vec3> accel;

	for(long long k = 1; k <= 3000; k++) {
		s.setStates(yoshida4(s, s.getStates(), s.dt));
		r.lookupAllWithAccelStep(states, accel, k, 0.0);
		std::vector<Vec3> expected = trueAccel(s, s.getStates());

		for(size_t i = 0; i < accel.size(); i++) {
			double rel = (accel[i] - expected[i]).mag() / expected[i].mag();
			if(rel > worstAll) worstAll = rel;
			if(static_cast<int>(i) == sun && rel > worstSun) worstSun = rel;
			if(static_cast<int>(i) == earth && rel > worstEarth) worstEarth = rel;
			if(static_cast<int>(i) == moon && rel > worstMoon) worstMoon = rel;
		}
	}

	CHECK(worstAll < 1e-6);
	CHECK(worstSun < 1e-11);
	CHECK(worstEarth < 1e-10);
	CHECK(worstMoon < 1e-8);
	CHECK(worstAll > 0.0); // all zero would mean the rail was compared with itself
}

TEST(accel_earth_magnitude_and_direction) {
	// Catches the derivative slot mix-up: Earth's velocity is ~30 km/s, its
	// acceleration is ~6e-3 m/s^2 and points almost straight at the Sun
	Rail& r = j2000Rail();
	SolarSystem s = freshSystem();

	std::vector<StateVector> states;
	std::vector<Vec3> accel;
	r.lookupAllWithAccelTime(states, accel, r.sys.epoch0);

	const int sun = s.indexOf(10);
	const int earth = s.indexOf(399);

	double mag = accel[earth].mag();
	CHECK(mag > 5.8e-3 && mag < 6.3e-3); // Sun at ~0.983 AU in January, plus the Moon

	Vec3 toSun = (states[sun].position - states[earth].position).normal();
	CHECK(accel[earth].normal().dot(toSun) > 0.99);
}

TEST(accel_momentum_balance) {
	// Every pull has an equal and opposite reaction, J2 included,
	// so the sum of mu_i * a_i is zero up to rounding
	Rail& r = j2000Rail();
	std::vector<StateVector> states;
	std::vector<Vec3> accel;

	for(long long step : {0LL, 5000LL, -7777LL, 123456LL}) {
		for(double frac : {0.0, 0.3, 0.9}) {
			r.lookupAllWithAccelStep(states, accel, step, frac);

			Vec3 sum;
			double scale = 0.0;
			for(size_t i = 0; i < accel.size(); i++) {
				Vec3 f = r.sys.getInfo(static_cast<int>(i)).mu * accel[i];
				sum += f;
				scale += f.mag();
			}
			CHECK(sum.mag() / scale < 1e-14);
		}
	}
}

TEST(accel_continuous_across_sample) {
	// Approach a common sample from the left and land on it. The force must not
	// jump at the boundary (a Hermite second derivative would). Measured ~2e-11,
	// which is just the real motion over 75 ns.
	Rail& r = j2000Rail();

	for(long long n : {1024LL * 3, -1024LL * 7, 1024LL * 100}) {
		std::vector<StateVector> sL, sR;
		std::vector<Vec3> aL, aR;
		r.lookupAllWithAccelStep(sL, aL, n - 1, 1.0 - 1e-9);
		r.lookupAllWithAccelStep(sR, aR, n, 0.0);

		for(size_t i = 0; i < aR.size(); i++) {
			CHECK((aL[i] - aR[i]).mag() / aR[i].mag() < 1e-9);
		}
	}
}

TEST(accel_matches_velocity_derivative) {
	// Central difference of interpolated velocities. The Hermite velocity is one
	// order lower than the position, so this is a loose sanity check (measured
	// worst ~2.3e-4, Jupiter, with a 10 s half-width)
	Rail& r = j2000Rail();
	const double d = 10.0;

	for(double steps : {12345.3, 50000.7, -33333.1}) {
		double t = r.sys.epoch0 + steps * r.sys.dt;

		std::vector<StateVector> plus, minus, states;
		std::vector<Vec3> accel;
		r.lookupAllTime(plus, t + d);
		r.lookupAllTime(minus, t - d);
		r.lookupAllWithAccelTime(states, accel, t);

		for(size_t i = 0; i < accel.size(); i++) {
			Vec3 fd = (plus[i].velocity - minus[i].velocity) / (2.0 * d);
			CHECK((fd - accel[i]).mag() / accel[i].mag() < 1e-3);
		}
	}
}

// ------------------------------------------------------------ time and single body

TEST(accel_time_matches_step) {
	Rail& r = j2000Rail();

	for(long long k : {0LL, 1LL, -1LL, 4096LL, -50000LL, 300000LL}) {
		std::vector<StateVector> sS, sT;
		std::vector<Vec3> aS, aT;
		r.lookupAllWithAccelStep(sS, aS, k, 0.0);
		r.lookupAllWithAccelTime(sT, aT, r.sys.epoch0 + static_cast<double>(k) * r.sys.dt);

		for(size_t i = 0; i < aS.size(); i++) {
			CHECK(sameVec(aS[i], aT[i]));
		}
	}
}

TEST(accel_time_between_steps) {
	// A time partway through a step lands between the accelerations at the two
	// ends (catches a fraction that is dropped)
	Rail& r = j2000Rail();

	std::vector<StateVector> s0, s1, sm;
	std::vector<Vec3> a0, a1, am;
	r.lookupAllWithAccelStep(s0, a0, 12345, 0.0);
	r.lookupAllWithAccelStep(s1, a1, 12346, 0.0);
	r.lookupAllWithAccelTime(sm, am, r.sys.epoch0 + 12345.5 * r.sys.dt);

	const int phobos = r.sys.indexOf(401); // fastest-changing body
	CHECK(!sameVec(am[phobos], a0[phobos]));
	CHECK(!sameVec(am[phobos], a1[phobos]));
	CHECK((am[phobos] - a0[phobos]).mag() < (a1[phobos] - a0[phobos]).mag());
}

TEST(accel_time_frac_rounds_to_one) {
	// Just below epoch0 the fraction rounds to 1; must not throw
	Rail& r = j2000Rail();
	double t = r.sys.epoch0 - 1e-17 * r.sys.dt;

	std::vector<StateVector> states;
	std::vector<Vec3> accel;
	bool thrown = false;
	try { r.lookupAllWithAccelTime(states, accel, t); } catch (const std::exception& e) { thrown = true; }
	CHECK(thrown == false);
}

TEST(accel_single_matches_all) {
	Rail& r = j2000Rail();
	double t = r.sys.epoch0 + 777.25 * r.sys.dt;

	std::vector<StateVector> states;
	std::vector<Vec3> accel;
	r.lookupAllWithAccelTime(states, accel, t);

	for(size_t i = 0; i < accel.size(); i++) {
		CHECK(sameVec(r.accelerationTime(static_cast<int>(i), t), accel[i]));
	}
}

// ------------------------------------------------------------ errors and outputs

TEST(accel_resizes_output) {
	Rail& r = j2000Rail();

	std::vector<StateVector> smallS(3), bigS(40);
	std::vector<Vec3> smallA(3), bigA(40);
	r.lookupAllWithAccelStep(smallS, smallA, 100, 0.5);
	r.lookupAllWithAccelStep(bigS, bigA, 100, 0.5);

	CHECK(smallS.size() == r.sys.size());
	CHECK(smallA.size() == r.sys.size());
	CHECK(bigS.size() == r.sys.size());
	CHECK(bigA.size() == r.sys.size());
}

TEST(accel_outside_throws) {
	Rail& r = j2000Rail();
	std::vector<StateVector> states;
	std::vector<Vec3> accel;

	bool after = false, before = false;
	try { r.lookupAllWithAccelStep(states, accel, r.sys.step, 0.5); } catch (const std::out_of_range& e) { after = true; }
	try { r.lookupAllWithAccelStep(states, accel, r.firstUsableStep() - 1, 0.5); } catch (const std::out_of_range& e) { before = true; }

	CHECK(after);
	CHECK(before);
}

TEST(accel_bad_args_throw) {
	Rail& r = j2000Rail();
	std::vector<StateVector> states;
	std::vector<Vec3> accel;

	bool nan = false, inf = false, huge = false, badFrac = false;
	try { r.lookupAllWithAccelTime(states, accel, std::numeric_limits<double>::quiet_NaN()); } catch (const std::invalid_argument& e) { nan = true; }
	try { r.lookupAllWithAccelTime(states, accel, std::numeric_limits<double>::infinity()); } catch (const std::invalid_argument& e) { inf = true; }
	try { r.lookupAllWithAccelTime(states, accel, 1e20); } catch (const std::out_of_range& e) { huge = true; }
	try { r.lookupAllWithAccelStep(states, accel, 0, 1.0); } catch (const std::invalid_argument& e) { badFrac = true; }

	CHECK(nan);
	CHECK(inf);
	CHECK(huge);
	CHECK(badFrac);

	bool negBody = false, bigBody = false;
	try { r.accelerationTime(-1, r.sys.epoch0); } catch (const std::out_of_range& e) { negBody = true; }
	try { r.accelerationTime(static_cast<int>(r.sys.size()), r.sys.epoch0); } catch (const std::out_of_range& e) { bigBody = true; }

	CHECK(negBody);
	CHECK(bigBody);
}