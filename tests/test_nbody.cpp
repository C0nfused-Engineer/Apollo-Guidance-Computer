// test_nbody.cpp
#include <cmath>
#include <cstdio>
#include "test.h"
#include "core/constants.h"
#include "env/system_loader.h"
#include "env/integrators.h"
#include "env/diagnostics.h"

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
	
	std::printf("    energy %.3e  ang mom %.3e  lin mom %.3e\n", Ee, Le, Pe);

	CHECK(Ee < 1e-12);
	CHECK(Le < 1e-10);
	CHECK(Pe < 1e-12);
}