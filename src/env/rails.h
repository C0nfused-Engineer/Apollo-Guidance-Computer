// rails.h
#ifndef RAILS_H
#define RAILS_H

#include <vector>
#include <utility>
#include <stdexcept>
#include <cmath>
#include "core/vec3.h"
#include "env/solar_system.h"
#include "env/integrators.h"
#include "core/constants.h"
#include "core/int_math.h"

struct Sample {
	Vec3 pos;
	Vec3 vel;
};

struct Track {
	std::vector<Sample> samples;
	long long capacity = 0;
	long long stride = 0;
	long long firstSample = 0;
	long long lastSample = -1;
	
	explicit Track(long long strd, long long totalSteps) {
		if(strd <= 0) throw std::invalid_argument("stride 0 error");
		if(totalSteps <= 0) throw std::invalid_argument("total steps 0 error");
		stride = strd;
		capacity = (totalSteps + strd - 1) / strd;
		samples.resize(capacity);
	}
	
	long long count() const {
		return lastSample - firstSample + 1;
	}
	
	bool holds(long long n) const {
		if(count() == 0) return false;
		return firstSample <= n && n <= lastSample;
	}
	
	const Sample& get(long long n) const {
		if(!holds(n)) throw std::out_of_range("sample requested does not exist");
		return samples[floorMod(n, capacity)];
	}
	
	void write(long long n, const Sample& smp) {
		if(count() == 0) {
			firstSample = lastSample = n;
			samples[floorMod(n, capacity)] = smp;
			return;
		}
		
		if(n == lastSample + 1) {
			samples[floorMod(n, capacity)] = smp;
			lastSample = n;
			if(count() > capacity) {
				firstSample = lastSample - capacity + 1;
			}
			return;
		}
		
		if(n == firstSample - 1) {
			if(count() == capacity) throw std::invalid_argument("capacity reached error");
			samples[floorMod(n, capacity)] = smp;
			firstSample = n;
			return;
		}
		
		throw std::runtime_error("write to track failure");
	}
	
	void reset() {
		firstSample = 0;
		lastSample = -1;
	}
};

struct Rail {
	SolarSystem sys;
	std::vector<Track> tracks;
	
	long long stepsAhead = 0;
	long long stepsBehind = 0;
	
	explicit Rail(SolarSystem s) {
		sys = std::move(s);
		if(sys.dt <= 0) {
			throw std::invalid_argument("must set system dt before generating rails");
		}
		
		stepsAhead = 2 * std::llround(constants::julian_sec_year / sys.dt);
		stepsBehind = 1 * std::llround(constants::julian_sec_year / sys.dt);
	}
};

std::vector<int> calculateStride(const SolarSystem& s, double epsilon, int maxStride = 1024);

#endif