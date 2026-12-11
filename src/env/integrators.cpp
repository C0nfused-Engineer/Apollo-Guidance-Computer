// integrators.cpp
#include <cmath>
#include <vector>
#include "env/integrators.h"
#include "env/gravity.h"
#include "env/solar_system.h"
#include "env/body.h"

namespace {
	void drift(std::vector<BodyState>& s, double dt) {
		for(auto& state : s) {
			state.position += dt*state.velocity;
		}
	}

	void kick(std::vector<BodyState>& s, const std::vector<BodyState>& a, double dt) {
		for(size_t i = 0; i < s.size(); i++) {
			s[i].velocity += dt*a[i].velocity;
		}
	}
}

std::vector<BodyState> lfDKDIntegrator(const SolarSystem& sol, const std::vector<BodyState>& states, double dt) {
	// leapfrogDKD
	// x1 = x0 + (dt/2)*v0 >> states.position += (dt/2)*states.velocity
	// v1 = v0 + dt*a(x1) >> states.velocity += dt*(acceleration of states)
	// x2 = x1 + (dt/2)*v1 >> states.position += (dt/2)*states.velocity
	std::vector<BodyState> wc = states;
	
	drift(wc, 0.5*dt);
	
	kick(wc, gravitation(sol, wc), dt);
	
	drift(wc, 0.5*dt);
	
	return wc;
}

std::vector<BodyState> yoshida4(const SolarSystem& sol, const std::vector<BodyState>& state, double dt) {
	// cbrt(2) as an exact literal: compilers and math libraries disagree on
	// std::cbrt(2.0) by one ulp, which breaks bit-for-bit determinism
	static const double c = 0x1.428a2f98d728bp+0;
	double w1 = 1.0/(2.0-c);
	double w0 = -c/(2.0-c);
	
	std::vector<BodyState> s0 = state; // Local Copy of State for modification
	s0 = lfDKDIntegrator(sol, s0, w1*dt); // Integrate s0 to s1
	s0 = lfDKDIntegrator(sol, s0, w0*dt); // Integrate s1 to s2
	s0 = lfDKDIntegrator(sol, s0, w1*dt); // Integrate s2 to s3
	
	return s0;
}