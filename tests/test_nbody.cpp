// test_nbody.cpp
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <vector>
#include "test.h"
#include "core/constants.h"
#include "env/system_loader.h"
#include "env/integrators.h"
#include "env/diagnostics.h"
#include "env/rails.h"
#include "rail_fixture.h"

TEST(nbody_60day_drift) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	
	const double E0 = totalEnergy(s, s.getStates());
	const Vec3 P0 = totalLinearMomentum(s, s.getStates());
	const Vec3 L0 = totalAngularMomentum(s, s.getStates());
	
	const long long steps = std::llround(60.0 * constants::sec_day / s.dt);
	for(long long i = 0; i < steps; i++) {
		s.setStates(yoshida4(s, s.getStates(), s.dt));
	}
	
	CHECK(s.step == steps);
	
	const double Ee = std::fabs(energyError(totalEnergy(s, s.getStates()), E0));
	const double Le = angMomentError(totalAngularMomentum(s, s.getStates()), L0);
	const double Pe = linMomentError(totalLinearMomentum(s, s.getStates()), P0, s, s.getStates());
	
	CHECK(Ee < 1e-12);
	CHECK(Le < 1e-10);
	CHECK(Pe < 1e-12);
}
// ------------------------------------------------------------ rail verification

// 360 days each way: stays inside the stride-1024 tracks' window edge
static long long verifyWindow() {
	return std::llround(360.0 * constants::sec_day / 75.0);
}

// The full check takes a few seconds, so run it once and share the result
static const std::vector<RailError>& j2000Verify() {
	static const std::vector<RailError> results = [] {
		SolarSystem s = buildFromFile("data/systems/j2000.sys");
		s.dt = 75.0;
		return verifyRails(j2000Rail(), 0, s.getStates(), verifyWindow());
	}();
	return results;
}

TEST(verify_size) {
	CHECK(j2000Verify().size() == 19);
}

TEST(verify_exact_at_samples) {
	// At sample steps the rail returns what the build integrated, and the
	// check repeats the same arithmetic, so the difference is exactly zero
	for(const RailError& e : j2000Verify()) {
		CHECK(e.maxSampleErr == 0.0);
	}
}

TEST(verify_max_position) {
	for(const RailError& e : j2000Verify()) {
		CHECK(e.maxPosErr < 1.5);
	}
}

TEST(verify_max_velocity) {
	for(const RailError& e : j2000Verify()) {
		CHECK(e.maxVelErr < 0.01);
	}
}

TEST(verify_averages_below_max) {
	for(const RailError& e : j2000Verify()) {
		CHECK(e.avgPosErr >= 0.0 && e.avgPosErr <= e.maxPosErr);
		CHECK(e.avgVelErr >= 0.0 && e.avgVelErr <= e.maxVelErr);
	}
}

TEST(verify_not_trivial) {
	// If the check compared the rail with itself, every error would be zero
	bool anyReal = false;
	for(const RailError& e : j2000Verify()) {
		if(e.avgPosErr > 0.01) anyReal = true;
	}
	CHECK(anyReal);
}

TEST(verify_worst_step_in_range) {
	const long long w = verifyWindow();
	for(const RailError& e : j2000Verify()) {
		CHECK(e.maxPosStep >= -w && e.maxPosStep <= w);
		CHECK(e.maxPosStep != 0);
	}
}

TEST(verify_known_values) {
	// Reference values measured Dec 2026 (eps = 1 m, dt = 75 s).
	// If you change the strides or the integrator on purpose, update these.
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	const std::vector<RailError>& e = j2000Verify();
	
	CHECK_NEAR(e[s.indexOf(503)].maxPosErr, 1.008, 0.1);    // Ganymede
	CHECK(e[s.indexOf(10)].maxPosErr < 0.01);               // Sun
}

TEST(verify_bad_args_throw) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	
	std::vector<StateVector> wrong(s.size() - 1);
	bool sizeThrew = false, windowThrew = false;
	try { verifyRails(j2000Rail(), 0, wrong, 10); } catch (const std::invalid_argument& e) { sizeThrew = true; }
	try { verifyRails(j2000Rail(), 0, s.getStates(), 0); } catch (const std::invalid_argument& e) { windowThrew = true; }
	
	CHECK(sizeThrew);
	CHECK(windowThrew);
}

TEST(verify_window_too_large_throws) {
	// 421,000 steps runs past where the stride-1024 tracks end
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	
	bool thrown = false;
	try { verifyRails(j2000Rail(), 0, s.getStates(), 421000); } catch (const std::out_of_range& e) { thrown = true; }
	CHECK(thrown);
}