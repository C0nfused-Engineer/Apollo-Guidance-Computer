// test_loader.cpp
#include <stdexcept>
#include "test.h"
#include "env/system_loader.h"

TEST(j2000_bodies) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	CHECK(s.size() == 19);
}

TEST(earth) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	int idx = s.indexOf(399);
	CHECK(s.getInfo(idx).name == "Earth");
	CHECK(s.getInfo(idx).parentIndex == s.indexOf(10));
	CHECK_NEAR(s.getInfo(idx).mu, 398600.435436e9, 1.0);
}

TEST(moon) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	int idx = s.indexOf(301);
	CHECK(s.getInfo(idx).parentIndex == s.indexOf(399));
}

TEST(phobos) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	int idx = s.indexOf(401);
	CHECK(s.getInfo(idx).parentIndex == s.indexOf(499));
}

TEST(indexOf_throw) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	bool thrown = false;
	try {
		s.indexOf(999);
	} catch (const std::invalid_argument& e) {
		thrown = true;
	}
	
	CHECK(thrown);	
}
TEST(oblateness_present_only_with_j2) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	
	const BodyInfo& earth = s.getInfo(s.indexOf(399));
	CHECK(earth.oblateness.has_value());
	CHECK_NEAR(earth.oblateness->j2, 1.082627e-3, 1e-12);
	CHECK_NEAR(earth.oblateness->poleVec.mag(), 1.0, 1e-15);
	double R = earth.oblateness->referenceRadius;
	CHECK_NEAR(earth.oblateness->j2Coefficient, 1.5 * 1.082627e-3 * earth.mu * R * R, 1e-3);
	
	// Phobos, Deimos and Pallas have a pole but no j2 line
	CHECK(!s.getInfo(s.indexOf(401)).oblateness.has_value());
	CHECK(!s.getInfo(s.indexOf(402)).oblateness.has_value());
	CHECK(!s.getInfo(s.indexOf(2000002)).oblateness.has_value());
}
