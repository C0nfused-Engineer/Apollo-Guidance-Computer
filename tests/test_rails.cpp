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