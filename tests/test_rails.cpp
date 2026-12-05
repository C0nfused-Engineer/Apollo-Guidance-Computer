// test_rails.cpp
#include "test.h"
#include "env/rails.h"
#include "env/system_loader.h"
#include "env/solar_system.h"

TEST(rails_throw) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	bool thrown = false;
	try {
		Rail r(s);
	} catch (const std::invalid_argument& e) {
		thrown = true;
	}
	
	CHECK(thrown);
}

TEST(rails_good) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	bool thrown = false;
	try {
		Rail r(s);
	} catch (const std::invalid_argument& e) {
		thrown = true;
	}
	
	CHECK(thrown == false);
}

TEST(rails_step75) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	CHECK(r.stepsAhead == 841536);
	CHECK(r.stepsBehind == 420768);
}

TEST(rails_step60) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 60.0;
	Rail r(s);
	
	CHECK(r.stepsAhead == 1051920);
	CHECK(r.stepsBehind == 525960);
}

TEST(rails_step7) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 7.0;
	Rail r(s);
	
	CHECK(r.stepsAhead == 9016458);
	CHECK(r.stepsBehind == 4508229);
}

TEST(stride_table) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	
	std::vector<int> stride = calculateStride(s, 1.0);
	
	CHECK(stride[s.indexOf(401)] == 4);
	CHECK(stride[s.indexOf(402)] == 8);
	CHECK(stride[s.indexOf(501)] == 8);
	CHECK(stride[s.indexOf(502)] == 16);
	CHECK(stride[s.indexOf(503)] == 32);
	CHECK(stride[s.indexOf(504)] == 64);
	CHECK(stride[s.indexOf(199)] == 64);
	CHECK(stride[s.indexOf(599)] == 64);
	CHECK(stride[s.indexOf(301)] == 128);
	CHECK(stride[s.indexOf(399)] == 256);
	CHECK(stride[s.indexOf(299)] == 256);
	CHECK(stride[s.indexOf(499)] == 256);
	CHECK(stride[s.indexOf(10)] == 1024);
	CHECK(stride[s.indexOf(699)] == 1024);
	CHECK(stride[s.indexOf(799)] == 1024);
	CHECK(stride[s.indexOf(899)] == 1024);
	CHECK(stride[s.indexOf(2000001)] == 1024);
	CHECK(stride[s.indexOf(2000002)] == 1024);
	CHECK(stride[s.indexOf(2000004)] == 1024);
}

TEST(stride_powers_2) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	
	std::vector<int> stride = calculateStride(s, 1.0);
	
	for(int st : stride) {
		bool range = st >= 1 && st <= 1024;
		int net = st & (st - 1);
	
		CHECK(range && net == 0);
	}
}

TEST(stride_scale_epsilon) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	
	std::vector<int> stride = calculateStride(s, 16.0);
	
	CHECK(stride[s.indexOf(401)] == 4 * 2);
	CHECK(stride[s.indexOf(402)] == 8 * 2);
	CHECK(stride[s.indexOf(501)] == 8 * 2);
	CHECK(stride[s.indexOf(502)] == 16 * 2);
	CHECK(stride[s.indexOf(503)] == 32 * 2);
	CHECK(stride[s.indexOf(504)] == 64 * 2);
	CHECK(stride[s.indexOf(199)] == 64 * 2);
	CHECK(stride[s.indexOf(599)] == 64 * 2);
	CHECK(stride[s.indexOf(301)] == 128 * 2);
	CHECK(stride[s.indexOf(399)] == 256 * 2);
	CHECK(stride[s.indexOf(299)] == 256 * 2);
	CHECK(stride[s.indexOf(499)] == 256 * 2);
}

static Sample tagged(long long n) {
	return Sample{Vec3(static_cast<double>(n), 0.0, 0.0), Vec3()};
}

TEST(track_constructor) {
	Track t(4, 12);                   // 12 / 4 = 3 exactly, + 2 slack
	CHECK(t.stride == 4);
	CHECK(t.capacity == 5);
	CHECK(static_cast<long long>(t.samples.size()) == t.capacity);
	CHECK(t.count() == 0);
	CHECK(!t.holds(0));
}
 
TEST(track_capacity_rounds_up) {
	CHECK(Track(4, 12).capacity == 5);    // 3.00 -> 3, + 2
	CHECK(Track(4, 13).capacity == 6);    // 3.25 -> 4, + 2
	CHECK(Track(4, 15).capacity == 6);    // 3.75 -> 4, + 2
	CHECK(Track(4, 16).capacity == 6);    // 4.00 -> 4, + 2
	CHECK(Track(1, 3).capacity == 5);
	CHECK(Track(1024, 1262304).capacity == 1235);   // the real rails window
}
 
TEST(track_constructor_rejects_bad_args) {
	bool zeroStride = false, negStride = false, zeroSteps = false;
	try { Track t(0, 10); }  catch(const std::invalid_argument&) { zeroStride = true; }
	try { Track t(-4, 10); } catch(const std::invalid_argument&) { negStride = true; }
	try { Track t(4, 0); }   catch(const std::invalid_argument&) { zeroSteps = true; }
	CHECK(zeroStride);
	CHECK(negStride);
	CHECK(zeroSteps);
}

TEST(track_ring_capacity5) {
	Track t(1, 3);                    // capacity 5
	CHECK(t.capacity == 5);
 
	// Forward: 0, 1, 2
	t.write(0, tagged(0));
	CHECK(t.firstSample == 0 && t.lastSample == 0);
	t.write(1, tagged(1));
	t.write(2, tagged(2));
	CHECK(t.firstSample == 0 && t.lastSample == 2);
	CHECK(t.count() == 3);
 
	// Backward: -1, -2 (now full)
	t.write(-1, tagged(-1));
	CHECK(t.firstSample == -1 && t.lastSample == 2);
	t.write(-2, tagged(-2));
	CHECK(t.firstSample == -2 && t.lastSample == 2);
	CHECK(t.count() == 5);
 
	// Every held sample reads back correctly
	for(long long n = -2; n <= 2; n++) {
		CHECK(t.holds(n));
		CHECK(t.get(n).pos.x() == static_cast<double>(n));
	}
 
	// Forward while full: 3 overwrites -2's slot, first moves up
	t.write(3, tagged(3));
	CHECK(t.firstSample == -1 && t.lastSample == 3);
	CHECK(t.count() == 5);
	CHECK(!t.holds(-2));
	CHECK(t.holds(-1));
	CHECK(t.holds(3));
	CHECK(!t.holds(4));
	CHECK(t.get(3).pos.x() == 3.0);
	CHECK(t.get(-1).pos.x() == -1.0);
 
	// get() on a sample no longer held must throw
	bool getThrew = false;
	try { t.get(-2); } catch(const std::exception&) { getThrew = true; }
	CHECK(getThrew);
 
	// Backward write that isn't first - 1 must throw
	bool backThrew = false;
	try { t.write(-3, tagged(-3)); } catch(const std::exception&) { backThrew = true; }
	CHECK(backThrew);
 
	// Forward write with a gap must throw
	bool gapThrew = false;
	try { t.write(5, tagged(5)); } catch(const std::exception&) { gapThrew = true; }
	CHECK(gapThrew);
 
	// Repeating a held sample must throw
	bool repeatThrew = false;
	try { t.write(2, tagged(2)); } catch(const std::exception&) { repeatThrew = true; }
	CHECK(repeatThrew);
 
	// The failed writes changed nothing
	CHECK(t.firstSample == -1 && t.lastSample == 3);
}
 
TEST(track_backward_overflow_throws) {
	Track t(1, 1);                    // capacity 3
	CHECK(t.capacity == 3);
 
	t.write(0, tagged(0));
	t.write(-1, tagged(-1));
	t.write(-2, tagged(-2));          // full: -2..0
 
	bool threw = false;
	try { t.write(-3, tagged(-3)); } catch(const std::exception&) { threw = true; }
	CHECK(threw);
	CHECK(t.firstSample == -2 && t.lastSample == 0);
}
 
TEST(track_long_forward_run) {
	// Many wraps around the ring: only the newest `capacity` samples survive
	Track t(1, 3);                    // capacity 5
	for(long long n = 0; n < 1000; n++) t.write(n, tagged(n));
 
	CHECK(t.firstSample == 995 && t.lastSample == 999);
	CHECK(t.count() == 5);
	for(long long n = 995; n <= 999; n++) {
		CHECK(t.get(n).pos.x() == static_cast<double>(n));
	}
	CHECK(!t.holds(994));
}

TEST(rail_construction) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	
	Rail r(s);
	CHECK(r.tracks.size() == 19);
	CHECK(r.tracks[s.indexOf(401)].stride == 4 && r.tracks[s.indexOf(401)].capacity == 315578);
	CHECK(r.tracks[s.indexOf(10)].stride == 1024 && r.tracks[s.indexOf(10)].capacity == 1235);
	
	for(const Track& t : r.tracks) {
		CHECK(t.count() == 0);
	}
}
// Fake body states for recording tests: every body's position x = step,
// so a recorded sample can be checked against the step it came from.
static std::vector<BodyState> stepStates(size_t bodies, long long step) {
	std::vector<BodyState> states(bodies);
	for(BodyState& b : states) {
		b.position = Vec3(static_cast<double>(step), 0.0, 0.0);
	}
	return states;
}

TEST(record_forward) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	for(long long k = 0; k <= 2048; k++) {
		r.recordStep(k, stepStates(r.tracks.size(), k));
	}
	
	const Track& phobos = r.tracks[s.indexOf(401)];
	const Track& earth = r.tracks[s.indexOf(399)];
	const Track& sun = r.tracks[s.indexOf(10)];
	
	CHECK(phobos.firstSample == 0 && phobos.lastSample == 512);
	CHECK(earth.firstSample == 0 && earth.lastSample == 8);
	CHECK(sun.firstSample == 0 && sun.lastSample == 2);
}

TEST(record_values) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	for(long long k = 0; k <= 2048; k++) {
		r.recordStep(k, stepStates(r.tracks.size(), k));
	}
	
	// sample n of a stride-S track was recorded at step n * S
	CHECK(r.tracks[s.indexOf(401)].get(100).pos.x() == 400.0);    // Phobos, stride 4
	CHECK(r.tracks[s.indexOf(399)].get(8).pos.x() == 2048.0);     // Earth, stride 256
	CHECK(r.tracks[s.indexOf(10)].get(2).pos.x() == 2048.0);      // Sun, stride 1024
	CHECK(r.tracks[s.indexOf(10)].get(0).pos.x() == 0.0);
}

TEST(record_backward) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	for(long long k = 0; k >= -2048; k--) {
		r.recordStep(k, stepStates(r.tracks.size(), k));
	}
	
	const Track& phobos = r.tracks[s.indexOf(401)];
	const Track& sun = r.tracks[s.indexOf(10)];
	
	CHECK(phobos.firstSample == -512 && phobos.lastSample == 0);
	CHECK(sun.firstSample == -2 && sun.lastSample == 0);
	CHECK(phobos.get(-100).pos.x() == -400.0);
	CHECK(sun.get(-2).pos.x() == -2048.0);
}

TEST(record_both_ways) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	// Step 0 once, then forward, then backward (the order the build uses)
	r.recordStep(0, stepStates(r.tracks.size(), 0));
	for(long long k = 1; k <= 1024; k++) {
		r.recordStep(k, stepStates(r.tracks.size(), k));
	}
	for(long long k = -1; k >= -1024; k--) {
		r.recordStep(k, stepStates(r.tracks.size(), k));
	}
	
	const Track& phobos = r.tracks[s.indexOf(401)];
	const Track& sun = r.tracks[s.indexOf(10)];
	
	CHECK(phobos.firstSample == -256 && phobos.lastSample == 256);
	CHECK(sun.firstSample == -1 && sun.lastSample == 1);
	CHECK(phobos.get(256).pos.x() == 1024.0);
	CHECK(phobos.get(-256).pos.x() == -1024.0);
}

TEST(record_skip_throws) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	r.recordStep(0, stepStates(r.tracks.size(), 0));
	
	// Skipping to step 8 leaves Phobos (stride 4) with a gap: sample 2 after sample 0
	bool thrown = false;
	try {
		r.recordStep(8, stepStates(r.tracks.size(), 8));
	} catch (const std::exception& e) {
		thrown = true;
	}
	
	CHECK(thrown);
}

TEST(record_repeat_throws) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	r.recordStep(0, stepStates(r.tracks.size(), 0));
	
	// Recording step 0 again would write sample 0 twice
	bool thrown = false;
	try {
		r.recordStep(0, stepStates(r.tracks.size(), 0));
	} catch (const std::exception& e) {
		thrown = true;
	}
	
	CHECK(thrown);
}

TEST(record_size_mismatch_throws) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	bool thrown = false;
	try {
		r.recordStep(0, stepStates(r.tracks.size() - 1, 0));
	} catch (const std::invalid_argument& e) {
		thrown = true;
	}
	
	CHECK(thrown);
}

// One J2000 rail built from start 0, shared by every test that only reads it.
// Built the first time a test asks for it, so the build happens once per run.
static Rail& j2000Rail() {
	static Rail r = [] {
		SolarSystem s = buildFromFile("data/systems/j2000.sys");
		s.dt = 75.0;
		Rail rail(s);
		rail.build(0, s.getStates());
		return rail;
	}();
	return r;
}
 
static bool sameVec(const Vec3& a, const Vec3& b) {
	return a.x() == b.x() && a.y() == b.y() && a.z() == b.z();
}
 
TEST(build_ranges_start0) {
	Rail& r = j2000Rail();
	
	// The earliest recorded step is the first multiple of the stride at or after
	// -stepsBehind, so the first sample rounds up: ceil(a / s) == -floorDiv(-a, s)
	for(const Track& t : r.tracks) {
		CHECK(t.firstSample == -floorDiv(r.stepsBehind, t.stride));
		CHECK(t.lastSample == floorDiv(r.stepsAhead, t.stride));
	}
	
	CHECK(r.sys.step == r.stepsAhead);
}
 
TEST(build_known_ranges) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	Rail& r = j2000Rail();
	
	const Track& phobos = r.tracks[s.indexOf(401)];
	const Track& sun = r.tracks[s.indexOf(10)];
	
	CHECK(phobos.firstSample == -105192 && phobos.lastSample == 210384);
	CHECK(sun.firstSample == -410 && sun.lastSample == 821);
}
 
TEST(build_start_sample) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	Rail& r = j2000Rail();
	
	// Sample 0 of every track is the J2000 state, bit for bit
	for(size_t i = 0; i < r.tracks.size(); i++) {
		const Sample& smp = r.tracks[i].get(0);
		CHECK(sameVec(smp.pos, s.getStates()[i].position));
		CHECK(sameVec(smp.vel, s.getStates()[i].velocity));
	}
}
 
TEST(build_backward_moves) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	Rail& r = j2000Rail();
	
	// If the backward pass didn't integrate, every backward sample would equal sample 0
	for(size_t i = 0; i < r.tracks.size(); i++) {
		CHECK(r.tracks[i].get(-1).pos.x() != r.tracks[i].get(0).pos.x());
	}
	
	const Track& earth = r.tracks[s.indexOf(399)];
	CHECK(earth.get(earth.firstSample).pos.x() != earth.get(0).pos.x());
}
 
TEST(build_forward_moves) {
	Rail& r = j2000Rail();
	
	for(size_t i = 0; i < r.tracks.size(); i++) {
		CHECK(r.tracks[i].get(1).pos.x() != r.tracks[i].get(0).pos.x());
	}
}
 
TEST(build_head_matches_last_sample) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	Rail& r = j2000Rail();
	
	// The head (sys) ends on the last step, and every stride divides it here,
	// so each track's last sample is the head's current state
	for(size_t i = 0; i < r.tracks.size(); i++) {
		const Track& t = r.tracks[i];
		if(floorMod(r.sys.step, t.stride) != 0) continue;
		CHECK(sameVec(t.get(t.lastSample).pos, r.sys.getStates()[i].position));
	}
}
 
TEST(build_start1000_then_rebuild) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	// A window centred on step 1000 ends 1000 steps later at both edges
	r.build(1000, s.getStates());
	for(const Track& t : r.tracks) {
		CHECK(t.firstSample == -floorDiv(r.stepsBehind - 1000, t.stride));
		CHECK(t.lastSample == floorDiv(1000 + r.stepsAhead, t.stride));
	}
	CHECK(r.sys.step == 1000 + r.stepsAhead);
	
	// Rebuilding the same rail from 0 must match the shared rail exactly:
	// proves reset clears the old window and the build is deterministic
	r.build(0, s.getStates());
	Rail& ref = j2000Rail();
	for(size_t i = 0; i < r.tracks.size(); i++) {
		const Track& a = r.tracks[i];
		const Track& b = ref.tracks[i];
		CHECK(a.firstSample == b.firstSample && a.lastSample == b.lastSample);
		CHECK(sameVec(a.get(a.firstSample).pos, b.get(b.firstSample).pos));
		CHECK(sameVec(a.get(a.lastSample).pos, b.get(b.lastSample).pos));
	}
}
 
TEST(build_bad_size_throws) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	Rail r(s);
	
	std::vector<BodyState> wrong(s.size() - 1);
	bool thrown = false;
	try {
		r.build(0, wrong);
	} catch (const std::invalid_argument& e) {
		thrown = true;
	}
	
	CHECK(thrown);
}