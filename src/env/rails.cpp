// rails.cpp
#include <algorithm>
#include <stdexcept>
#include <cmath>
#include "env/rails.h"
#include "env/solar_system.h"
#include "core/vec3.h"

std::vector<int> calculateStride(const SolarSystem& s, double epsilon, int maxStride = 1024) {
	if(s.dt <= 0) throw std::invalid_argument("dt undefined");
	std::vector<double> demand;
	demand.resize(s.size());
	
	const std::vector<BodyInfo>& infos = s.getInfos();
	const std::vector<BodyState>& states = s.getStates();
	
	for(size_t i = 0; i < states.size(); i++) {
		if(infos[i].parentId == noParent) continue;
		int parentIdx = infos[i].parentId;
		
		// Relative Position and vel
		Vec3 pos = states[i].position - states[parentIdx].position;
		Vec3 vel = states[i].velocity - states[parentIdx].velocity;
		
		double mu = infos[i].mu + infos[parentIdx].mu;
		
		double h = pos.cross(vel).mag();
		
		double E = 0.5 * vel.dot(vel) - mu / pos.mag();
		if(E >= 0) {
			throw std::invalid_argument("orbit unbounded error in system file");
		}
		
		double a = -mu / (2.0 * E);
		double e = std::sqrt(std::max(1 + (2.0 * E * h * h) / (mu * mu), 0.0));
		double r_p = a * (1 - e);
		
		double demandC = std::pow((h/(r_p*r_p)), 4.0) / r_p;
		if(demandC > demand[i]) {
			demand[i] = demandC;
		}
		
		double demandP = (infos[i].mu / mu) * demandC;
		if(demandP > demand[parentIdx]) {
			demand[parentIdx] = demandP;
		}
	}
	
	std::vector<int> strides;
	strides.resize(s.size());
	
	for(size_t i = 0; i < demand.size(); i++) {
		if(demand[i] == 0) {
			strides[i] = maxStride;
			continue;
		}
		double h_sample = std::pow(384.0*epsilon/demand[i], 0.25);
		double steps = std::clamp(std::floor(h_sample / s.dt), 1.0, static_cast<double>(maxStride));
		
		int step = 1;
		while(step * 2 <= steps) {
			step *= 2;
		}
		
		strides[i] = step;
	}
	
	return strides;
}