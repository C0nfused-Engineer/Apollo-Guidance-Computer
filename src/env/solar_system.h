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

constexpr int noParent = -1;

struct BodyInfo {
	std::string name;
	int naifId = -1;
	double mu = std::numeric_limits<double>::quiet_NaN(); // m3/s2
	double radius = std::numeric_limits<double>::quiet_NaN(); // mean, m
	int parentIndex = noParent;
	Vec3 poleVec;
	double j2Coefficient = -1;
	double j2 = -1;
	double referenceRadius = -1;
};

struct BodyState {
	Vec3 position; // holds position in state, and velocity in derivative
	Vec3 velocity; // holds velocity in state, and acceleration in derivative
	
	BodyState operator+(const BodyState& b) const {
		return BodyState{position + b.position, velocity + b.velocity};
	}
	
	BodyState& operator+=(const BodyState& b) {
		position += b.position;
		velocity += b.velocity;
		return *this;
	}
	
	BodyState operator-(const BodyState& b) const {
		return BodyState{position - b.position, velocity - b.velocity};
	}
	
	BodyState& operator-=(const BodyState& b) {
		position -= b.position;
		velocity -= b.velocity;
		return *this;
	}

	
	BodyState operator*(double s) const {
		return BodyState{s * position, s * velocity};
	}
	
	BodyState& operator*=(double s) {
		position *= s;
		velocity *= s;
		return *this;
	}
};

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
		const BodyInfo& getInfo(int idx) const { return bodyInfos.at(idx); }		
		const std::vector<BodyInfo>& getInfos() const { return bodyInfos; }		
		const std::vector<BodyState>& getStates() const { return bodyStates; }		
		void setStates(const std::vector<BodyState>& s, long long stp = 1);		
		const BodyState& getState(int idx) const { return bodyStates.at(idx); }		
		double currentTime() const;
};

#endif