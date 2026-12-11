// rails.h
#ifndef RAILS_H
#define RAILS_H

#include <vector>
#include <stdexcept>
#include <map>
#include "core/vec3.h"
#include "env/solar_system.h"
#include "env/body_info.h"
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
	
	explicit Track(long long strd, long long totalSteps);
	long long count() const { return lastSample - firstSample + 1; }
	void write(long long n, const Sample& smp);
	void reset();	
	
	bool holds(long long n) const {
		if(count() == 0) return false;
		return firstSample <= n && n <= lastSample;
	}
	
	const Sample& get(long long n) const {
		if(!holds(n)) throw std::out_of_range("sample requested does not exist");
		return samples[floorMod(n, capacity)];
	}
};

struct Rail {
	SolarSystem sys;
	std::vector<Track> tracks;
	std::map<long long, std::vector<StateVector>> checkpoints;
	
	static constexpr long long checkpointInterval = 32768;
	long long lookBackMargin = 0;
	long long stepsAhead = 0;
	long long stepsBehind = 0;
	
	explicit Rail(SolarSystem s);
	
	void recordStep(long long step, const std::vector<StateVector>& states);
	void build(long long start, const std::vector<StateVector>& startState);
	StateVector lookupStep(int body, long long step, double frac) const;
	StateVector lookupTime(int body, double t) const;
	void lookupAllStep(std::vector<StateVector>& out, long long step, double frac) const;
	void lookupAllTime(std::vector<StateVector>& out, double t) const;
	long long firstUsableStep() const;
	long long lastUsableStep() const;
	long long advanceStep(long long nowStep, long long budget);
	long long advanceTime(double t, long long budget);
	void addCheckpoint(long long step, const std::vector<StateVector>& states);
	void jumpToStep(long long target);
	void jumpToTime(double t);
	void lookupAllWithAccelStep(std::vector<StateVector>& statesOut, std::vector<Vec3>& accelOut, long long step, double frac) const;
	void lookupAllWithAccelTime(std::vector<StateVector>& statesOut, std::vector<Vec3>& accelOut, double t) const;
	Vec3 accelerationTime(size_t body, double t) const;
	void timeToStep(double t, long long& step, double& frac) const;
};

std::vector<int> calculateStride(const SolarSystem& s, double epsilon, int maxStride = 1024);
StateVector interpolate(const Sample& n0, const Sample& n1, double h, double tau);
#endif