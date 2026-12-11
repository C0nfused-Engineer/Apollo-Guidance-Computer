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
#include "env/body.h"

struct SolarSystem {
	private:
		std::vector<BodyInfo> bodyInfos;
		std::vector<BodyState> bodyStates;
		
		std::unordered_map<int, int> lookup;
	
	public:
		double epoch0 = 0.0; // seconds since J2000(TDB), s
		long long step = 0;
		double dt = 0;
		
		int addBody(BodyInfo info, BodyState state);		
		int indexOf(int naifId) const;
		size_t size() const { return bodyStates.size(); }
		bool contains(int naifId) const;		
		const BodyInfo& getInfo(int idx) const { return bodyInfos[idx]; }		
		const std::vector<BodyInfo>& getInfos() const { return bodyInfos; }		
		const std::vector<BodyState>& getStates() const { return bodyStates; }		
		void setStates(const std::vector<BodyState>& s, long long stp = 1);		
		const BodyState& getState(int idx) const { return bodyStates.at(idx); }		
		double currentTime() const;
};

#endif