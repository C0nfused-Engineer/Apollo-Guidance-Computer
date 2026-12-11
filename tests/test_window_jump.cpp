// test_window_jump.cpp
#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <vector>
#include "test.h"
#include "core/constants.h"
#include "core/int_math.h"
#include "env/rails.h"
#include "env/system_loader.h"
#include "env/solar_system.h"
#include "rail_fixture.h"

// Jumps change the rail, so most tests build their own (about 4 s each in release)
static Rail freshJumpRail() {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	r.build(0, s.getStates());
	return r;
}

static const long long dayStep = 1152;    // 86400 s / 75 s

// Every sample both rails hold at or after fromStep is identical, bit for bit
static bool sameSamplesFrom(const Rail& a, const Rail& b, long long fromStep) {
	for(size_t i = 0; i < a.tracks.size(); i++) {
		const Track& ta = a.tracks[i];
		const Track& tb = b.tracks[i];
		
		long long first = std::max(ta.firstSample, tb.firstSample);
		first = std::max(first, -floorDiv(-fromStep, ta.stride));    // first sample at or after fromStep
		long long last = std::min(ta.lastSample, tb.lastSample);
		
		for(long long n = first; n <= last; n++) {
			if(!sameVec(ta.get(n).pos, tb.get(n).pos)) return false;
			if(!sameVec(ta.get(n).vel, tb.get(n).vel)) return false;
		}
	}
	return true;
}

// ------------------------------------------------------------ checkpoints

TEST(checkpoints_saved) {
	Rail& r = j2000Rail();
	const long long K = Rail::checkpointInterval;
	
	// Every multiple of K inside the J2000 window is saved, including 0
	for(long long c = -floorDiv(r.stepsBehind, K) * K; c <= r.stepsAhead; c += K) {
		CHECK(r.checkpoints.contains(c));
	}
	CHECK(r.checkpoints.begin()->first == -393216);    // -12 * K
	CHECK(r.checkpoints.rbegin()->first == 819200);    //  25 * K
	CHECK(r.checkpoints.size() == 38);
	
	// And nothing that isn't a multiple of K
	for(const auto& [step, states] : r.checkpoints) {
		CHECK(floorMod(step, K) == 0);
		CHECK(states.size() == r.tracks.size());
	}
}

TEST(checkpoint_matches_samples) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	Rail& r = j2000Rail();
	const long long K = Rail::checkpointInterval;
	
	// The checkpoint at 0 is the J2000 state
	const std::vector<StateVector>& c0 = r.checkpoints.at(0);
	for(size_t i = 0; i < c0.size(); i++) {
		CHECK(sameVec(c0[i].position, s.getStates()[i].position));
		CHECK(sameVec(c0[i].velocity, s.getStates()[i].velocity));
	}
	
	// Every stride divides K, so each track has a sample exactly at a checkpoint
	for(long long c : {-K, K, 10 * K}) {
		const std::vector<StateVector>& cs = r.checkpoints.at(c);
		for(size_t i = 0; i < r.tracks.size(); i++) {
			const Track& t = r.tracks[i];
			CHECK(sameVec(cs[i].position, t.get(c / t.stride).pos));
			CHECK(sameVec(cs[i].velocity, t.get(c / t.stride).vel));
		}
	}
}

// ------------------------------------------------------------ jumpToStep

TEST(jump_unbuilt_throws) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	bool thrown = false;
	try { r.jumpToStep(0); } catch (const std::logic_error& e) { thrown = true; }
	CHECK(thrown);
}

TEST(jump_within_window) {
	// 100 days ahead is inside the J2000 window: no rebuild, just an advance
	Rail r = freshJumpRail();
	r.jumpToStep(100 * dayStep);
	
	CHECK(r.sys.step == 100 * dayStep + r.stepsAhead);
	
	// Without a rebuild, the old backward-pass samples are untouched, so they
	// still match the shared rail exactly. A rebuild from a later checkpoint
	// would have re-integrated them backward and changed their last bits.
	CHECK(sameSamplesFrom(r, j2000Rail(), -200 * dayStep));
}

TEST(jump_forward_and_back) {
	// Four years ahead is far past the window, so this rebuilds from the last
	// checkpoint and integrates forward. Jumping back to 0 then rebuilds from
	// the checkpoint at 0, which must reproduce the original build exactly.
	Rail r = freshJumpRail();
	
	long long target = 4 * 365 * dayStep;
	r.jumpToStep(target);
	CHECK(r.sys.step == target + r.stepsAhead);
	CHECK(r.firstUsableStep() <= target - 360 * dayStep);
	CHECK(r.checkpoints.rbegin()->first >= target);
	
	r.jumpToStep(0);
	Rail& ref = j2000Rail();
	CHECK(r.sys.step == ref.sys.step);
	for(size_t i = 0; i < r.tracks.size(); i++) {
		CHECK(r.tracks[i].firstSample == ref.tracks[i].firstSample);
		CHECK(r.tracks[i].lastSample == ref.tracks[i].lastSample);
	}
	CHECK(sameSamplesFrom(r, ref, -r.stepsBehind));
}

TEST(jump_equals_advance) {
	// A rail that jumps to day 1000 and one that advances there agree exactly
	// from the checkpoint the jump rebuilt from onward. Before that checkpoint
	// the jumped rail's samples came from integrating backward, so only the
	// forward part is compared bit for bit.
	long long target = 1000 * dayStep;
	
	Rail advanced = freshJumpRail();
	advanced.advanceStep(target, std::numeric_limits<long long>::max());
	
	Rail jumped = freshJumpRail();
	long long rebuildFrom = std::prev(jumped.checkpoints.upper_bound(target))->first;
	jumped.jumpToStep(target);
	
	CHECK(jumped.sys.step == advanced.sys.step);
	CHECK(sameSamplesFrom(jumped, advanced, rebuildFrom));
}

TEST(jump_before_window) {
	// Two years before J2000 is before every checkpoint, so the rail walks
	// backward one build at a time until it has a checkpoint before the target
	Rail r = freshJumpRail();
	long long target = -2 * 365 * dayStep;
	r.jumpToStep(target);
	
	CHECK(r.checkpoints.begin()->first <= target);
	CHECK(r.sys.step == target + r.stepsAhead);
	
	std::vector<StateVector> out;
	bool thrown = false;
	try {
		r.lookupAllStep(out, target, 0.0);
		r.lookupAllStep(out, target - 360 * dayStep, 0.0);
		r.lookupAllStep(out, target + 700 * dayStep, 0.0);
	} catch (const std::exception& e) {
		thrown = true;
	}
	CHECK(thrown == false);
	
	// The checkpoint at 0 survived every rebuild unchanged
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	CHECK(r.checkpoints.contains(0));
	CHECK(sameVec(r.checkpoints.at(0)[0].position, s.getStates()[0].position));
}

// ------------------------------------------------------------ jumpToTime

TEST(jump_time_matches_step) {
	Rail r = freshJumpRail();
	r.jumpToTime(r.sys.epoch0 + 10.0 * constants::sec_day + 30.0);    // part-way through a step
	CHECK(r.sys.step == 10 * dayStep + r.stepsAhead);
}

TEST(jump_time_bad_throws) {
	// Throws before touching anything, so the shared rail is safe
	Rail& r = j2000Rail();
	long long head = r.sys.step;
	
	bool nan = false, huge = false;
	try { r.jumpToTime(std::numeric_limits<double>::quiet_NaN()); } catch (const std::invalid_argument& e) { nan = true; }
	try { r.jumpToTime(1e20); } catch (const std::out_of_range& e) { huge = true; }
	
	CHECK(nan);
	CHECK(huge);
	CHECK(r.sys.step == head);
}