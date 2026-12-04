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