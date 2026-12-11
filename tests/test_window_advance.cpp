// test_window_advance.cpp
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>
#include "test.h"
#include "core/constants.h"
#include "env/rails.h"
#include "env/system_loader.h"
#include "env/solar_system.h"
#include "rail_fixture.h"

// advance changes the rail, so these tests can't use the shared j2000Rail().
// Each one builds its own (about 4 s in release).
static Rail freshRail() {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	r.build(0, s.getStates());
	return r;
}

static const long long stepsPerDay = 1152;    // 86400 s / 75 s

// ------------------------------------------------------------ usable range

TEST(usable_range_after_build) {
	Rail& r = j2000Rail();
	
	// Set by the stride-1024 tracks, which stop short of the window edges
	CHECK(r.firstUsableStep() == -419840);
	CHECK(r.lastUsableStep() == 840704);
}

TEST(usable_range_unbuilt_throws) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	bool firstThrew = false, lastThrew = false;
	try { r.firstUsableStep(); } catch (const std::logic_error& e) { firstThrew = true; }
	try { r.lastUsableStep(); } catch (const std::logic_error& e) { lastThrew = true; }
	
	CHECK(firstThrew);
	CHECK(lastThrew);
}

// ------------------------------------------------------------ advanceStep

TEST(advance_bad_budget_throws) {
	// Throws before touching anything, so the shared rail is safe to use
	Rail& r = j2000Rail();
	long long head = r.sys.step;
	
	bool thrown = false;
	try { r.advanceStep(stepsPerDay, -1); } catch (const std::invalid_argument& e) { thrown = true; }
	
	CHECK(thrown);
	CHECK(r.sys.step == head);
}

TEST(advance_noop_then_one_day) {
	Rail r = freshRail();
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	const Track& phobos = r.tracks[s.indexOf(401)];
	
	// Right after a build from 0, the head is already 2 years past step 0
	CHECK(r.advanceStep(0, 100000) == 0);
	CHECK(r.sys.step == r.stepsAhead);
	
	// One day later: exactly one day of steps
	long long lastBefore = phobos.lastSample;
	CHECK(r.advanceStep(stepsPerDay, 100000) == stepsPerDay);
	CHECK(r.sys.step == stepsPerDay + r.stepsAhead);
	
	// Phobos (stride 4) gained 288 samples; its ring is full, so the oldest were dropped
	CHECK(phobos.lastSample == lastBefore + stepsPerDay / 4);
	CHECK(phobos.count() == phobos.capacity);
	CHECK(phobos.firstSample == phobos.lastSample - phobos.capacity + 1);
	
	// Calling again with the same "now" does nothing
	CHECK(r.advanceStep(stepsPerDay, 100000) == 0);
}

TEST(advance_budget) {
	Rail r = freshRail();
	long long head = r.sys.step;
	
	// Wants a full day of steps but may only take 100 per call
	CHECK(r.advanceStep(stepsPerDay, 100) == 100);
	CHECK(r.sys.step == head + 100);
	CHECK(r.advanceStep(stepsPerDay, 100) == 100);
	CHECK(r.sys.step == head + 200);
	
	// A zero budget is allowed and does nothing
	CHECK(r.advanceStep(stepsPerDay, 0) == 0);
	CHECK(r.sys.step == head + 200);
	
	// A large budget finishes the job: 1152 - 200 = 952 steps left
	CHECK(r.advanceStep(stepsPerDay, 100000) == stepsPerDay - 200);
	CHECK(r.sys.step == head + stepsPerDay);
}

// ------------------------------------------------------------ advanceTime

TEST(advance_time_one_day) {
	Rail r = freshRail();
	long long head = r.sys.step;
	
	// One day in seconds is the same as one day in steps
	CHECK(r.advanceTime(r.sys.epoch0 + constants::sec_day, 100000) == stepsPerDay);
	CHECK(r.sys.step == head + stepsPerDay);
	
	// Part-way through a step still counts as that step: no extra step taken
	CHECK(r.advanceTime(r.sys.epoch0 + constants::sec_day + 30.0, 100000) == 0);
}

TEST(advance_time_bad_throws) {
	// Both throw before touching anything, so the shared rail is safe
	Rail& r = j2000Rail();
	
	bool nan = false, huge = false;
	try { r.advanceTime(std::numeric_limits<double>::quiet_NaN(), 100); } catch (const std::invalid_argument& e) { nan = true; }
	try { r.advanceTime(1e20, 100); } catch (const std::out_of_range& e) { huge = true; }
	
	CHECK(nan);
	CHECK(huge);
}

// ------------------------------------------------------------ long run

TEST(advance_long_run) {
	// Four years, one day at a time. The tracks hold about three years,
	// so every slot of every ring buffer is overwritten at least once.
	Rail r = freshRail();
	std::vector<StateVector> out;
	
	const long long days = 4 * 365;
	const long long behind = 360 * stepsPerDay;
	const long long ahead = 700 * stepsPerDay;
	
	bool lookupFailed = false;
	bool forgotJ2000 = false;
	
	for(long long d = 1; d <= days; d++) {
		long long now = d * stepsPerDay;
		r.advanceStep(now, std::numeric_limits<long long>::max());
		
		// Now, a year back and two years forward must all be available
		try {
			r.lookupAllStep(out, now, 0.0);
			r.lookupAllStep(out, now - behind, 0.0);
			r.lookupAllStep(out, now + ahead, 0.0);
		} catch (const std::exception& e) {
			lookupFailed = true;
		}
		
		// After 400 days, J2000 itself has fallen out of the window
		if(d == 400) {
			try { r.lookupAllStep(out, 0, 0.0); } catch (const std::out_of_range& e) { forgotJ2000 = true; }
		}
	}
	
	CHECK(lookupFailed == false);
	CHECK(forgotJ2000);
	CHECK(r.sys.step == days * stepsPerDay + r.stepsAhead);
	
	// Memory never grew: every track is exactly full
	for(const Track& t : r.tracks) {
		CHECK(t.count() == t.capacity);
		CHECK(static_cast<long long>(t.samples.size()) == t.capacity);
	}
	
	// The usable range moved with "now"
	CHECK(r.firstUsableStep() <= days * stepsPerDay - behind);
	CHECK(r.lastUsableStep() >= days * stepsPerDay + ahead);
}