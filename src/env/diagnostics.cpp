// diagnostics.cpp
#include <stdexcept>
#include <vector>
#include <cmath>
#include <algorithm>
#include "env/diagnostics.h"
#include "env/solar_system.h"
#include "env/body_info.h"
#include "env/rails.h"
#include "env/integrators.h"
#include "core/int_math.h"
#include "core/constants.h"
#include "core/vec3.h"

double totalEnergy(const SolarSystem& s, const std::vector<StateVector>& states) {
	if(states.size() != s.size()) throw std::invalid_argument("state vector size mismatch");
	
	double KE = 0.0; // KE in Joule*G
	double PE = 0.0; // PE in Joule*G
	for(size_t i = 0; i < states.size(); i++) {
		double mu_i = s.getInfo(static_cast<int>(i)).mu;
		double v2 = (states[i].velocity).dot(states[i].velocity);
		KE += 0.5 * mu_i * v2;
		
		for(size_t j = i + 1; j < states.size(); j++) {
			double mu_j = s.getInfo(static_cast<int>(j)).mu;
			
			double r_ij = (states[j].position - states[i].position).mag();
			PE += -mu_i*mu_j/r_ij;
		}
	}
	
	double PEj2 = 0;
	for(size_t i = 0; i < states.size(); i++) {
		const StateVector& body = states[i];
		const BodyInfo& bodyI = s.getInfo(static_cast<int>(i)); 
		if(bodyI.parentIndex != noParent && s.getInfo(bodyI.parentIndex).oblateness) {
			const StateVector& parent = states[bodyI.parentIndex];
			const BodyInfo& parentI = s.getInfo(bodyI.parentIndex);
			Vec3 r = body.position - parent.position;
			double r2 = r.dot(r);
			Vec3 rUnit = r.normal();
			double sinLat = rUnit.dot(parentI.oblateness->poleVec);
			
			PEj2 += (bodyI.mu*parentI.oblateness->j2Coefficient*(3*sinLat*sinLat - 1))/(3*r2*r.mag());
		}
	}
	
	return (KE + PE + PEj2) / constants::G;
}

Vec3 totalLinearMomentum(const SolarSystem& s, const std::vector<StateVector>& states) {
	if(states.size() != s.size()) throw std::invalid_argument("state vector size mismatch");
	
	Vec3 P_total = Vec3(); // linear momentum in Ns*G
	for(size_t i = 0; i < states.size(); i++) {
		double mu = s.getInfo(static_cast<int>(i)).mu;
		P_total += mu * states[i].velocity;
	}
	
	return P_total / constants::G;
}

Vec3 totalAngularMomentum(const SolarSystem& s, const std::vector<StateVector>& states) {
	if(states.size() != s.size()) throw std::invalid_argument("state vector size mismatch");
	
	Vec3 L_total = Vec3(); // angular momentum in Ns*G
	for(size_t i = 0; i < states.size(); i++) {
		double mu = s.getInfo(static_cast<int>(i)).mu;
		L_total += mu * (states[i].position.cross(states[i].velocity));
	}
	
	return L_total / constants::G;
}

double energyError(double E, double E0) {
	return (E - E0) / std::fabs(E0);
}

double angMomentError(const Vec3& L, const Vec3& L0) {
	return (L - L0).mag() / L0.mag();
}

double linMomentError(const Vec3& P, const Vec3& P0, const SolarSystem& s, const std::vector<StateVector>& states) {
	if(states.size() != s.size()) throw std::invalid_argument("state vector size mismatch");
	
	double numerator = (P - P0).mag();
	double denom = 0;
	for(size_t i = 0; i < states.size(); i++) {
		double mu = s.getInfo(static_cast<int>(i)).mu;
		denom += mu * states[i].velocity.mag();
	}
	
	return numerator / (denom / constants::G);
}

std::vector<RailError> verifyRails(const Rail& r, long long start, const std::vector<StateVector>& init, long long window) {
	if(r.tracks.size() != init.size()) throw std::invalid_argument("track body size mismatch");
	if(window <= 0) throw std::invalid_argument("posititve non-zero window required");
	
	std::vector<RailError> results(init.size());
	std::vector<StateVector> looked;
	long long count = 0;
	
	auto compare = [&](long long k, const std::vector<StateVector>& exact) {
		r.lookupAllStep(looked, k, 0.0);
		
		for(size_t i = 0; i < r.tracks.size(); i++) {
			double posErr = (looked[i].position - exact[i].position).mag();
			double velErr = (looked[i].velocity - exact[i].velocity).mag();
			
			if(posErr > results[i].maxPosErr) {
				results[i].maxPosErr = posErr;
				results[i].maxPosStep = k;
			}
			
			if(velErr > results[i].maxVelErr) {
				results[i].maxVelErr = velErr;
			}
			
			results[i].avgPosErr += posErr;
			results[i].avgVelErr += velErr;
			
			if(floorMod(k, r.tracks[i].stride) == 0) {
				results[i].maxSampleErr = std::max(results[i].maxSampleErr, posErr);
			}
		}
		
		count += 1;
	};
	
	std::vector<StateVector> states = init;
	for(long long i = 0; i < window; i++) {
		states = yoshida4(r.sys, states, r.sys.dt);
		compare(start + i + 1, states);
	}
	
	states = init;
	for(long long i = 0; i < window; i++) {
		states = yoshida4(r.sys, states, -r.sys.dt);
		compare(start - i - 1, states);
	}
	
	for(size_t i = 0; i < r.tracks.size(); i++) {
		results[i].avgPosErr /= static_cast<double>(count);
		results[i].avgVelErr /= static_cast<double>(count);
	}
	
	return results;
}