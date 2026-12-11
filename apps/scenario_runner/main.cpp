// Apollo Guidance Computer: Aerospace Engineering Simulation
#include <iostream>
#include "core/constants.h"
#include "core/vec3.h"
#include "env/solar_system.h"
#include "env/system_loader.h"
#include "env/gravity.h"
#include "env/diagnostics.h"
#include "env/integrators.h"

#include <cmath>
#include <cstdio>

using Integrator = std::vector<StateVector> (*)(const SolarSystem&, const std::vector<StateVector>&, double);

int main(int /*argc*/, char* /*argv*/[]) {
	SolarSystem sys = buildFromFile("data/systems/j2000.sys");

	for(size_t i = 0; i < sys.size(); i++) {
		auto info = sys.getInfo(static_cast<int>(i));
		
		std::printf("Body %i: %s | mu: %f naifID: %i r: %f pIdx: %i\n", static_cast<int>(i), info.name.c_str(), info.mu, info.naifId, info.radius, info.parentIndex);
	}

	double E0 = totalEnergy(sys, sys.getStates());
	Vec3 P0 = totalLinearMomentum(sys, sys.getStates());
	Vec3 L0 = totalAngularMomentum(sys, sys.getStates());
	
	std::cin.get();
	
	std::printf("Day 0 >> Total E: %.6e, Total Momentum: %.6e(Linear), %.6e(Angular)\n", E0, P0.mag(), L0.mag());
	
	double dt = 75.0;
	sys.dt = dt;
	int stepTotal = static_cast<int>(std::ceil(60*constants::sec_day / dt));
	int stepsPerDay = static_cast<int>(std::round(constants::sec_day / dt));
	
	int step = 0;
	Integrator I = yoshida4;
	while(step < stepTotal) {
		std::vector<StateVector> next = I(sys, sys.getStates(), sys.dt);
		sys.setStates(next);
		
		if((step + 1) % stepsPerDay == 0) {
			double E = totalEnergy(sys, sys.getStates());
			Vec3 P = totalLinearMomentum(sys, sys.getStates());
			Vec3 L = totalAngularMomentum(sys, sys.getStates());
		
			double Ee = energyError(E, E0);
			double Le = angMomentError(L, L0);
			double Pe = linMomentError(P, P0, sys, sys.getStates());
		
			std::printf("Day %i >> Energy Err: %.6e, Momentum Err: %.6e(Linear), %.6e(Angular)\n", ((step + 1) / stepsPerDay), Ee, Pe, Le);
			
			Vec3 phobPos = sys.getState(sys.indexOf(401)).position;
			Vec3 marsPos = sys.getState(sys.indexOf(499)).position;
			phobPos -= marsPos;
			
			Vec3 ioPos = sys.getState(sys.indexOf(501)).position;
			Vec3 jupPos = sys.getState(sys.indexOf(599)).position;
			ioPos -= jupPos;
			
			std::cout << "Phobos Pos: " + (phobPos/1000.0).toString() + "\n";
			std::cout << "Io Pos: " + (ioPos/1000.0).toString() + "\n";
		}
		
		step++;
	}
	
	return 0;
}