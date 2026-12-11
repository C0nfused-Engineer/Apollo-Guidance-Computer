// test_lookup.cpp
#include <cmath>
#include <limits>
#include <stdexcept>
#include "test.h"
#include "core/int_math.h"
#include "env/rails.h"
#include "env/system_loader.h"
#include "env/solar_system.h"
#include "rail_fixture.h"

TEST(lookup_at_samples_exact) {
	Rail& r = j2000Rail();
	
	// At a sample step with frac 0, lookup returns the stored sample bit for bit
	for(size_t i = 0; i < r.tracks.size(); i++) {
		const Track& t = r.tracks[i];
		int body = static_cast<int>(i);
		
		for(long long n : {t.firstSample, -10LL, 0LL, 10LL, t.lastSample}) {
			StateVector b = r.lookupStep(body, n * t.stride, 0.0);
			CHECK(sameVec(b.position, t.get(n).pos));
			CHECK(sameVec(b.velocity, t.get(n).vel));
		}
	}
}

TEST(lookup_last_sample) {
	Rail& r = j2000Rail();
	
	// The last sample of each track has no n + 1, so this only works if
	// the tau == 0 case returns the sample directly instead of interpolating
	for(size_t i = 0; i < r.tracks.size(); i++) {
		const Track& t = r.tracks[i];
		int body = static_cast<int>(i);
		
		bool thrown = false;
		StateVector b{};
		try { b = r.lookupStep(body, t.lastSample * t.stride, 0.0); } catch (const std::exception& e) { thrown = true; }
		CHECK(thrown == false);
		CHECK(sameVec(b.position, t.get(t.lastSample).pos));
	}
}

TEST(lookup_outside_throws) {
	Rail& r = j2000Rail();
	
	for(size_t i = 0; i < r.tracks.size(); i++) {
		const Track& t = r.tracks[i];
		int body = static_cast<int>(i);
		
		// Past the head
		bool after = false;
		try { r.lookupStep(body, r.sys.step, 0.5); } catch (const std::out_of_range& e) { after = true; }
		CHECK(after);
		
		// Just before the first sample
		bool before = false;
		try { r.lookupStep(body, t.firstSample * t.stride - 1, 0.5); } catch (const std::out_of_range& e) { before = true; }
		CHECK(before);
	}
}

TEST(lookup_bad_args_throw) {
	Rail& r = j2000Rail();
	
	bool negBody = false, bigBody = false, negFrac = false, oneFrac = false;
	try { r.lookupStep(-1, 0, 0.0); } catch (const std::out_of_range& e) { negBody = true; }
	try { r.lookupStep(static_cast<int>(r.tracks.size()), 0, 0.0); } catch (const std::out_of_range& e) { bigBody = true; }
	try { r.lookupStep(0, 0, -0.1); } catch (const std::invalid_argument& e) { negFrac = true; }
	try { r.lookupStep(0, 0, 1.0); } catch (const std::invalid_argument& e) { oneFrac = true; }
	
	CHECK(negBody);
	CHECK(bigBody);
	CHECK(negFrac);
	CHECK(oneFrac);
}

TEST(lookup_sun_is_valid) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	Rail& r = j2000Rail();
	
	// Body index 0 is the Sun, a valid body
	bool thrown = false;
	try { r.lookupStep(s.indexOf(10), 0, 0.0); } catch (const std::exception& e) { thrown = true; }
	CHECK(thrown == false);
}

TEST(lookup_velocity_consistent) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	Rail& r = j2000Rail();
	
	// The returned velocity matches the slope of the returned positions.
	// Times are chosen between samples so interpolation is really used.
	double t = 1000.0 * r.sys.dt + 0.37 * r.sys.dt;
	for(int naif : {399, 301, 401, 599}) {
		int body = s.indexOf(naif);
		StateVector mid = r.lookupTime(body, t);
		StateVector lo = r.lookupTime(body, t - 1.0);
		StateVector hi = r.lookupTime(body, t + 1.0);
		
		Vec3 slope = (hi.position - lo.position) / 2.0;
		CHECK_NEAR(slope.x(), mid.velocity.x(), 1e-3);
		CHECK_NEAR(slope.y(), mid.velocity.y(), 1e-3);
		CHECK_NEAR(slope.z(), mid.velocity.z(), 1e-3);
	}
}

TEST(lookup_continuous_across_sample) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	Rail& r = j2000Rail();
	
	// Just before and exactly at a sample boundary, the curve agrees:
	// position within millimetres, velocity within micrometres per second
	int phobos = s.indexOf(401);
	long long boundary = 400 * r.tracks[phobos].stride;
	StateVector before = r.lookupStep(phobos, boundary - 1, 1.0 - 1e-9);
	StateVector at = r.lookupStep(phobos, boundary, 0.0);
	
	CHECK_NEAR(before.position.x(), at.position.x(), 1e-2);
	CHECK_NEAR(before.position.y(), at.position.y(), 1e-2);
	CHECK_NEAR(before.position.z(), at.position.z(), 1e-2);
	CHECK_NEAR(before.velocity.x(), at.velocity.x(), 1e-6);
	CHECK_NEAR(before.velocity.y(), at.velocity.y(), 1e-6);
	CHECK_NEAR(before.velocity.z(), at.velocity.z(), 1e-6);
}

// ------------------------------------------------------------ lookupTime

TEST(lookup_time_matches_step) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	Rail& r = j2000Rail();
	
	for(int naif : {10, 399, 401}) {
		int body = s.indexOf(naif);
		
		// Whole steps: identical
		for(long long k : {-5000LL, -3LL, 0LL, 7LL, 12345LL}) {
			double t = r.sys.epoch0 + static_cast<double>(k) * r.sys.dt;
			StateVector a = r.lookupTime(body, t);
			StateVector b = r.lookupStep(body, k, 0.0);
			CHECK(sameVec(a.position, b.position));
			CHECK(sameVec(a.velocity, b.velocity));
		}
		
		// Between steps: equal to rounding
		double t = r.sys.epoch0 + (12345.0 + 0.3) * r.sys.dt;
		StateVector a = r.lookupTime(body, t);
		StateVector b = r.lookupStep(body, 12345, 0.3);
		CHECK_NEAR(a.position.x(), b.position.x(), 1e-3);
		CHECK_NEAR(a.position.y(), b.position.y(), 1e-3);
		CHECK_NEAR(a.position.z(), b.position.z(), 1e-3);
	}
}

TEST(lookup_time_negative) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	Rail& r = j2000Rail();
	
	// t = -100 s is step -1.333..., which floors to step -2 with frac 2/3.
	// A plain cast would give step -1 with a negative fraction and throw.
	int phobos = s.indexOf(401);
	StateVector a = r.lookupTime(phobos, -100.0);
	StateVector b = r.lookupStep(phobos, -2, 2.0 / 3.0);
	
	CHECK_NEAR(a.position.x(), b.position.x(), 1e-3);
	CHECK_NEAR(a.position.y(), b.position.y(), 1e-3);
	CHECK_NEAR(a.position.z(), b.position.z(), 1e-3);
}

TEST(lookup_time_frac_rounds_to_one) {
	Rail& r = j2000Rail();
	
	// s = -1e-17 floors to -1, and 1 - 1e-17 rounds to exactly 1.0 in a double.
	// lookupTime must turn that into step 0, frac 0 instead of throwing.
	double t = r.sys.epoch0 - 1e-17 * r.sys.dt;
	
	bool thrown = false;
	StateVector a{};
	try { a = r.lookupTime(0, t); } catch (const std::exception& e) { thrown = true; }
	CHECK(thrown == false);
	CHECK(sameVec(a.position, r.tracks[0].get(0).pos));
}

TEST(lookup_time_bad_throws) {
	Rail& r = j2000Rail();
	
	bool nan = false, inf = false, huge = false;
	try { r.lookupTime(0, std::numeric_limits<double>::quiet_NaN()); } catch (const std::invalid_argument& e) { nan = true; }
	try { r.lookupTime(0, std::numeric_limits<double>::infinity()); } catch (const std::invalid_argument& e) { inf = true; }
	try { r.lookupTime(0, 1e20); } catch (const std::out_of_range& e) { huge = true; }
	
	CHECK(nan);
	CHECK(inf);
	CHECK(huge);
}
// ------------------------------------------------------------ all bodies

TEST(lookup_all_step_matches_single) {
	Rail& r = j2000Rail();
	
	std::vector<StateVector> out;
	r.lookupAllStep(out, 12345, 0.3);
	
	CHECK(out.size() == r.tracks.size());
	for(size_t i = 0; i < out.size(); i++) {
		StateVector one = r.lookupStep(static_cast<int>(i), 12345, 0.3);
		CHECK(sameVec(out[i].position, one.position));
		CHECK(sameVec(out[i].velocity, one.velocity));
	}
}

TEST(lookup_all_time_matches_single) {
	Rail& r = j2000Rail();
	
	double t = r.sys.epoch0 + (12345.0 + 0.3) * r.sys.dt;
	std::vector<StateVector> out;
	r.lookupAllTime(out, t);
	
	CHECK(out.size() == r.tracks.size());
	for(size_t i = 0; i < out.size(); i++) {
		StateVector one = r.lookupTime(static_cast<int>(i), t);
		CHECK(sameVec(out[i].position, one.position));
		CHECK(sameVec(out[i].velocity, one.velocity));
	}
}

TEST(lookup_all_time_is_between_steps) {
	Rail& r = j2000Rail();
	
	// A time 0.3 of the way through a step must not return the state at the
	// start of the step (catches a fraction that is always 0)
	double t = r.sys.epoch0 + (12345.0 + 0.3) * r.sys.dt;
	std::vector<StateVector> between, start;
	r.lookupAllTime(between, t);
	r.lookupAllStep(start, 12345, 0.0);
	
	for(size_t i = 0; i < between.size(); i++) {
		CHECK(between[i].position.x() != start[i].position.x());
	}
}

TEST(lookup_all_time_frac_rounds_to_one) {
	Rail& r = j2000Rail();
	
	double t = r.sys.epoch0 - 1e-17 * r.sys.dt;
	std::vector<StateVector> out;
	
	bool thrown = false;
	try { r.lookupAllTime(out, t); } catch (const std::exception& e) { thrown = true; }
	CHECK(thrown == false);
	
	for(size_t i = 0; i < out.size(); i++) {
		CHECK(sameVec(out[i].position, r.tracks[i].get(0).pos));
	}
}

TEST(lookup_all_resizes_output) {
	Rail& r = j2000Rail();
	
	// The output vector is resized whatever size it arrives with
	std::vector<StateVector> small(3);
	std::vector<StateVector> big(50);
	r.lookupAllStep(small, 0, 0.0);
	r.lookupAllTime(big, r.sys.epoch0);
	
	CHECK(small.size() == r.tracks.size());
	CHECK(big.size() == r.tracks.size());
}

TEST(lookup_all_time_bad_throws) {
	Rail& r = j2000Rail();
	std::vector<StateVector> out;
	
	bool nan = false, huge = false;
	try { r.lookupAllTime(out, std::numeric_limits<double>::quiet_NaN()); } catch (const std::invalid_argument& e) { nan = true; }
	try { r.lookupAllTime(out, 1e20); } catch (const std::out_of_range& e) { huge = true; }
	
	CHECK(nan);
	CHECK(huge);
}