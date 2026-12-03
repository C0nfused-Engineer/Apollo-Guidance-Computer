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
		
		int addBody(BodyInfo info, BodyState state) {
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
		
		int indexOf(int naifId) const {
			auto it = lookup.find(naifId);
			if(it == lookup.end()) throw std::invalid_argument("planet naifId: " + std::to_string(naifId) + " does not exist in lookup");
			
			return it->second;
		}
		
		size_t size() const {
			return bodyStates.size();
		}
		
		bool contains(int naifId) const {
			auto it = lookup.find(naifId);
			return it != lookup.end();
		}
		
		const BodyInfo& getInfo(int idx) const {
			return bodyInfos.at(idx);
		}
		
		const std::vector<BodyInfo>& getInfos() const {
			return bodyStates;
		}
		
		const std::vector<BodyState>& getStates() const {
			return bodyStates;
		}
		
		void setStates(const std::vector<BodyState>& s, long long stp = 1) {
			if(s.size() != bodyStates.size()) throw std::invalid_argument("size mismatch");
			bodyStates = s;
			step += stp;
		}
		
		const BodyState& getState(int idx) const {
			return bodyStates.at(idx);
		}
		
		double currentTime() const {
			return epoch0 + static_cast<double>(step) * dt;
		}
};

#endif