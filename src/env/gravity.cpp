// gravity.cpp
#include <stdexcept>
#include <cmath>
#include "env/gravity.h"
#include "env/solar_system.h"
#include "env/body_info.h"

std::vector<StateVector> gravitation(const SolarSystem& s, const std::vector<StateVector>& state) {
	const size_t n = state.size();
	if(n != s.size()) throw std::invalid_argument("state array size mismatch to solar system");

	// Derivative layout: position slot holds velocity, velocity slot holds acceleration
	std::vector<StateVector> deriv(n); // Vec3 default-constructs to zero
	for(size_t i = 0; i < n; i++) {
		deriv[i].position = state[i].velocity;
	}

	for(size_t i = 0; i < n; i++) {
		const double mu_i = s.getInfo(static_cast<int>(i)).mu;
		const Vec3& pos_i = state[i].position;

		for(size_t j = i + 1; j < n; j++) {
			const double mu_j = s.getInfo(static_cast<int>(j)).mu;

			Vec3 r = state[j].position - pos_i; // points from i to j
			double r2 = r.dot(r);
			if(r2 == 0.0) throw std::runtime_error("distance between bodies cannot be 0");

			double invR3 = 1.0 / (r2 * std::sqrt(r2));
			deriv[i].velocity += (mu_j * invR3) * r; // j pulls i toward j
			deriv[j].velocity -= (mu_i * invR3) * r; // i pulls j toward i
		}
	}

	// J2 Acceleration
	for(size_t i = 0; i < n; i++) {
		const StateVector& body = state[i];
		const BodyInfo& bodyI = s.getInfo(static_cast<int>(i)); 
		if(bodyI.parentIndex != noParent && s.getInfo(bodyI.parentIndex).oblateness) {
			const StateVector& parent = state[bodyI.parentIndex];
			const BodyInfo& parentI = s.getInfo(bodyI.parentIndex);
			Vec3 r = body.position - parent.position;
			double r2 = r.dot(r);
			Vec3 rUnit = r.normal();
			double sinLat = rUnit.dot(parentI.oblateness->poleVec);
			
			Vec3 aJ2 = -(parentI.oblateness->j2Coefficient/(r2*r2))*((1 - 5*sinLat*sinLat)*rUnit + 2*sinLat*parentI.oblateness->poleVec);
			
			deriv[i].velocity += aJ2;
			deriv[bodyI.parentIndex].velocity -= (bodyI.mu/parentI.mu)*aJ2;
		}
	}

	return deriv;
}
