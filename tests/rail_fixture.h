// rail_fixture.h - shared test helpers for the rails tests
#ifndef RAIL_FIXTURE_H
#define RAIL_FIXTURE_H

#include "core/vec3.h"
#include "env/rails.h"
#include "env/system_loader.h"
#include "env/solar_system.h"

// One J2000 rail built from start 0, shared by every test file that includes this.
// `inline` means every test file gets the same function, so the static rail
// inside it exists once and is built only once per test run.
inline Rail& j2000Rail() {
	static Rail r = [] {
		SolarSystem s = buildFromFile("data/systems/j2000.sys");
		s.dt = 75.0;
		Rail rail(s);
		rail.build(0, s.getStates());
		return rail;
	}();
	return r;
}

inline bool sameVec(const Vec3& a, const Vec3& b) {
	return a.x() == b.x() && a.y() == b.y() && a.z() == b.z();
}

#endif