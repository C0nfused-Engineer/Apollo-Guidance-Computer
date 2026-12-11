// solar_system.h
#ifndef SOLAR_SYSTEM_H
#define SOLAR_SYSTEM_H

#include <unordered_map>
#include <string>
#include <vector>
#include <limits>
#include <stdexcept>
#include <utility>
#include "core/vec3.h"
#include "core/state.h"
#include "env/body_info.h"

struct SolarSystem {
	private:
		std::vector<BodyInfo> bodyInfos;
		std::vector<StateVector> bodyStates;
		
		std::unordered_map<int, int> lookup;
	
	public:
		double epoch0 = 0.0; // seconds since J2000(TDB), s
		long long step = 0;
		double dt = 0;
		
		int addBody(BodyInfo info, StateVector state);		
		int indexOf(int naifId) const;
		size_t size() const { return bodyStates.size(); }
		bool contains(int naifId) const;		
		const BodyInfo& getInfo(int idx) const { return bodyInfos[idx]; }		
		const std::vector<BodyInfo>& getInfos() const { return bodyInfos; }		
		const std::vector<StateVector>& getStates() const { return bodyStates; }		
		void setStates(const std::vector<StateVector>& s, long long stp = 1);		
		const StateVector& getState(int idx) const { return bodyStates.at(idx); }		
		double currentTime() const;
};

#endif