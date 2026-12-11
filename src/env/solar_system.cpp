// solar_system.cpp
#include <unordered_map>
#include <string>
#include <vector>
#include <limits>
#include <stdexcept>
#include <utility>
#include "env/solar_system.h"
#include "env/body_info.h"
#include "core/vec3.h"

int SolarSystem::addBody(BodyInfo info, StateVector state) {
	int idx = static_cast<int>(bodyInfos.size());
	int pId = info.parentIndex;
	
	if(lookup.find(info.naifId) != lookup.end()) {
		throw std::invalid_argument("body with same naifId already exists");
	}
	
	if(pId != noParent && !(pId >= 0 && pId < idx)) {
		throw std::invalid_argument("parent body does not yet exist");
	}
	
	lookup.emplace(info.naifId, idx);
	
	bodyInfos.emplace_back(std::move(info));
	bodyStates.emplace_back(std::move(state));
	
	return idx;
}

int SolarSystem::indexOf(int naifId) const {
	auto it = lookup.find(naifId);
	if(it == lookup.end()) throw std::invalid_argument("planet naifId: " + std::to_string(naifId) + " does not exist in lookup");
	
	return it->second;
}

bool SolarSystem::contains(int naifId) const {
	auto it = lookup.find(naifId);
	return it != lookup.end();
}

void SolarSystem::setStates(const std::vector<StateVector>& s, long long stp) {
	if(s.size() != bodyStates.size()) throw std::invalid_argument("size mismatch");
	bodyStates = s;
	step += stp;
}

double SolarSystem::currentTime() const {
	return epoch0 + static_cast<double>(step) * dt;
}