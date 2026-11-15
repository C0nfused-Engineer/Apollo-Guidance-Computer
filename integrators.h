// integrators.h
#ifndef INTEGRATORS_H
#define INTEGRATORS_H

#include <vector>
#include <cmath>
#include "solar_system.h"
#include "gravity.h"

inline std::vector<BodyState> eulerIntegrator(const SolarSystem& sol, const std::vector<BodyState>& states, double dt) {
	std::vector<BodyState> deriv = gravitation(sol, states);
	
	// euler equation x2 = x1 + v*dt, v2 = v1 + a*dt
	return states + deriv*dt;
}

inline std::vector<BodyState> rk4Integrator(const SolarSystem& sol, const std::vector<BodyState>& states, double dt) {
	std::vector<BodyState> k1 = gravitation(sol, states);
	std::vector<BodyState> k2 = gravitation(sol, (states + 0.5*dt*k1));
	std::vector<BodyState> k3 = gravitation(sol, (states + 0.5*dt*k2));
	std::vector<BodyState> k4 = gravitation(sol, (states + dt*k3));
	
	return states + (dt/6.0)*(k1 + 2*k2 + 2*k3 + k4);
}

inline void drift(std::vector<BodyState>& s, double dt) {
	for(auto& state : s) {
		state.position += dt*state.velocity;
	}
}

inline void kick(std::vector<BodyState>& s, const std::vector<BodyState>& a, double dt) {
	for(size_t i = 0; i < s.size(); i++) {
		s[i].velocity += dt*a[i].velocity;
	}
}

inline std::vector<BodyState> lfDKDIntegrator(const SolarSystem& sol, const std::vector<BodyState>& states, double dt) {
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

inline std::vector<BodyState> yoshida4(const SolarSystem& sol, const std::vector<BodyState>& state, double dt) {
	double c = std::cbrt(2.0);
	double w1 = 1.0/(2.0-c);
	double w0 = -c/(2.0-c);
	
	std::vector<BodyState> s0 = state; // Local Copy of State for modification
	s0 = lfDKDIntegrator(sol, s0, w1*dt); // Integrate s0 to s1
	s0 = lfDKDIntegrator(sol, s0, w0*dt); // Integrate s1 to s2
	s0 = lfDKDIntegrator(sol, s0, w1*dt); // Integrate s2 to s3
	
	return s0;
}

#endif