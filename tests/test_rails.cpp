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
	CHECK(r.stepsBehind == -420768);
}

TEST(rails_step60) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 60.0;
	Rail r(s);
	
	CHECK(r.stepsAhead == 1051920);
	CHECK(r.stepsBehind == -525960);
}

TEST(rails_step7) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 7.0;
	Rail r(s);
	
	CHECK(r.stepsAhead == 9016458);
	CHECK(r.stepsBehind == -4508229);
}

TEST(stride_table) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;
	
	std::vector<int> stride = calculateStride(&s, 1.0);
}