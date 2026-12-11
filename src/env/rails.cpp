// rails.cpp
#include <algorithm>
#include <stdexcept>
#include <cmath>
#include <limits>
#include <iterator>
#include "env/rails.h"
#include "env/solar_system.h"
#include "env/body_info.h"
#include "env/integrators.h"
#include "core/vec3.h"
#include "core/constants.h"
#include "env/gravity.h"

void Rail::timeToStep(double t, long long& step, double& frac) const {
	if(!std::isfinite(t)) throw std::invalid_argument("must query finite time");

	double s = (t - sys.epoch0) / sys.dt;
	if(std::abs(s) > 10e15) throw std::out_of_range("undefined range");
	
	step = static_cast<long long>(std::floor(s));
	frac = s - static_cast<double>(step);
	
	if(frac >= 1) {
		step++;
		frac = 0.0;
	}
}


Track::Track(long long strd, long long totalSteps) {
	if(strd <= 0) throw std::invalid_argument("stride 0 error");
	if(totalSteps <= 0) throw std::invalid_argument("total steps 0 error");
	stride = strd;
	capacity = ((totalSteps + strd - 1) / strd) + 2;
	samples.resize(capacity);
}

void Track::write(long long n, const Sample& smp) {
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

void Track::reset() {
	firstSample = 0;
	lastSample = -1;
}

Rail::Rail(SolarSystem s) {
	sys = std::move(s);
	if(sys.dt <= 0) {
		throw std::invalid_argument("must set system dt before generating rails");
	}
	
	stepsAhead = 2 * std::llround(constants::julian_sec_year / sys.dt);
	stepsBehind = 1 * std::llround(constants::julian_sec_year / sys.dt);
	
	std::vector<int> strd = calculateStride(sys, 1.0);
	tracks.reserve(sys.size());
	
	for(size_t i = 0; i < sys.size(); i++) {
		tracks.emplace_back(static_cast<long long>(strd[i]), stepsAhead + stepsBehind);
	}
	
	lookBackMargin = std::llround(360.0 * constants::sec_day / sys.dt);
}

void Rail::recordStep(long long step, const std::vector<StateVector>& states) {
	if(states.size() != tracks.size()) throw std::invalid_argument("track vector size mismatch");
	
	for(size_t i = 0; i < tracks.size(); i++) {
		Track& t = tracks[i];
		
		if(floorMod(step, t.stride) != 0) continue;
		long long sampleN = floorDiv(step, t.stride);
		t.write(sampleN, Sample{states[i].position, states[i].velocity});
	}
	
	if(floorMod(step, checkpointInterval) == 0) {
		addCheckpoint(step, states);
	}
}

void Rail::build(long long start, const std::vector<StateVector>& startState) {
	if(startState.size() != sys.size()) throw std::invalid_argument("state system size mismatch");
	for(auto& t : tracks) {
		t.reset();
	}
	
	sys.step = start;
	sys.setStates(startState, 0);
	
	recordStep(start, startState);
	
	std::vector<StateVector> local = startState;
	long long current = start;
	while(current > (start - stepsBehind)) {
		local = yoshida4(sys, local, -sys.dt);
		current--;
		
		recordStep(current, local);
	}
	
	while(sys.step < (stepsAhead + start)) {
		sys.setStates(yoshida4(sys, sys.getStates(), sys.dt));
		
		recordStep(sys.step, sys.getStates());
	}
}

std::vector<int> calculateStride(const SolarSystem& s, double epsilon, int maxStride) {
	if(s.dt <= 0) throw std::invalid_argument("dt undefined");
	std::vector<double> demand;
	demand.resize(s.size());
	
	const std::vector<BodyInfo>& infos = s.getInfos();
	const std::vector<StateVector>& states = s.getStates();
	
	for(size_t i = 0; i < states.size(); i++) {
		if(infos[i].parentIndex == noParent) continue;
		int parentIdx = infos[i].parentIndex;
		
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
		
		double demandC = std::pow((h/(r_p*r_p)), 4.0) * r_p;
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

StateVector Rail::lookupStep(int body, long long step, double frac) const {
	if(body < 0 || static_cast<size_t>(body) >= tracks.size()) throw std::out_of_range("body index is out of range");
	if(frac < 0 || frac >= 1) throw std::invalid_argument("fractional step invalid");
	
	const Track& bodyTrack = tracks[body];
	long long n = floorDiv(step, bodyTrack.stride);
	long long m = floorMod(step, bodyTrack.stride);
	
	double tau = (static_cast<double>(m) + frac) / static_cast<double>(bodyTrack.stride);
	if(tau == 0) {
		Sample s = bodyTrack.get(n);
		return StateVector{s.pos, s.vel};
	}
	
	if(!bodyTrack.holds(n) || !bodyTrack.holds(n + 1)) throw std::out_of_range("step is out of range");
	
	double h = static_cast<double>(bodyTrack.stride) * sys.dt;
	
	return interpolate(bodyTrack.get(n), bodyTrack.get(n + 1), h, tau);
}

StateVector Rail::lookupTime(int body, double t) const {
	long long step;
	double frac;
	
	timeToStep(t, step, frac);
	
	return lookupStep(body, step, frac);
}

void Rail::lookupAllStep(std::vector<StateVector>& out, long long step, double frac) const {
	out.resize(sys.size());
	
	for(size_t i = 0; i < out.size(); i++) {
		out[i] = lookupStep(static_cast<int>(i), step, frac);
	}
}

void Rail::lookupAllTime(std::vector<StateVector>& out, double t) const {
	long long step;
	double frac;
	
	timeToStep(t, step, frac);
	out.resize(sys.size());
	for(size_t i = 0; i < out.size(); i++) {
		out[i] = lookupStep(static_cast<int>(i), step, frac);
	}
}

long long Rail::firstUsableStep() const {
	long long firstUsable = std::numeric_limits<long long>::lowest();
	for(const Track& t : tracks) {
		if(t.count() == 0) throw std::logic_error("uninitialized track");
		long long trackFirst = t.firstSample * t.stride;
		if(trackFirst > firstUsable) firstUsable = trackFirst;
	}
	
	return firstUsable;
}

long long Rail::lastUsableStep() const {
	long long lastUsable = std::numeric_limits<long long>::max();
	for(const Track& t : tracks) {
		if(t.count() == 0) throw std::logic_error("uninitialized track");
		long long trackLast = t.lastSample * t.stride;
		if(trackLast < lastUsable) lastUsable = trackLast;
	}
	
	return lastUsable;
}

long long Rail::advanceStep(long long nowStep, long long budget) {
	if(budget < 0) throw std::invalid_argument("advance requires non-negative step budget");
	long long target = nowStep + stepsAhead;
	long long taken = 0;
	
	while(sys.step < target && taken < budget) {
		sys.setStates(yoshida4(sys, sys.getStates(), sys.dt));
		recordStep(sys.step, sys.getStates());
		taken += 1;
	}
	
	return taken;
}

long long Rail::advanceTime(double t, long long budget) {
	long long step;
	double frac;
	
	timeToStep(t, step, frac);
	
	return advanceStep(step, budget);
}

void Rail::addCheckpoint(long long step, const std::vector<StateVector>& states) {
	checkpoints.try_emplace(step, states);
}

void Rail::jumpToStep(long long target) {
	if(checkpoints.empty()) throw std::logic_error("checkpoint map is empty");
	if(firstUsableStep() <= target - lookBackMargin && target <= lastUsableStep()) {
		advanceStep(target, std::numeric_limits<long long>::max());
		return;
	}
	
	while(target < checkpoints.begin()->first) {
		long long earliest = checkpoints.begin()->first;
		build(earliest, checkpoints.begin()->second);
		
		if(checkpoints.begin()->first == earliest) throw std::logic_error("earliest checkpoint did not update");
	}
	
	auto it = checkpoints.upper_bound(target);
	it = std::prev(it);
	build(it->first, it->second);
	
	advanceStep(target, std::numeric_limits<long long>::max());
}

void Rail::jumpToTime(double t) {
	long long step;
	double frac;
	
	timeToStep(t, step, frac);
	
	jumpToStep(step);
}

void Rail::lookupAllWithAccelStep(std::vector<StateVector>& statesOut, std::vector<Vec3>& accelOut, long long step, double frac) const {
	lookupAllStep(statesOut, step, frac);
	std::vector<StateVector> deriv = gravitation(sys, statesOut);
	
	accelOut.resize(sys.size());
	for(size_t i = 0; i < deriv.size(); i++) {
		accelOut[i] = deriv[i].velocity;
	}
}

void Rail::lookupAllWithAccelTime(std::vector<StateVector>& statesOut, std::vector<Vec3>& accelOut, double t) const {
	long long step;
	double frac;
	
	timeToStep(t, step, frac);
	
	lookupAllWithAccelStep(statesOut, accelOut, step, frac);
}

Vec3 Rail::accelerationTime(size_t body, double t) const {
	if(body >= sys.size()) throw std::out_of_range("body index does not exist in system");

	std::vector<StateVector> tempStates;
	std::vector<Vec3> tempAccel;
	lookupAllWithAccelTime(tempStates, tempAccel, t);
	return tempAccel[body];
}

StateVector interpolate(const Sample& n0, const Sample& n1, double h, double tau) {
	if(h <= 0) throw std::invalid_argument("h must be positive, non-zero");
	double tau2 = tau * tau;
	double tau3 = tau2 * tau;
	
	// Position Weights
	double h00 = 2 * tau3 - 3 * tau2 + 1;
	double h10 = tau3 - 2 * tau2 + tau;
	double h01 = -2 * tau3 + 3 * tau2;
	double h11 = tau3 - tau2;
	
	Vec3 p = h00 * n0.pos + h10 * h * n0.vel + h01 * n1.pos + h11 * h * n1.vel;
	
	// Velocity Weights
	double h00p = 6 * tau2 - 6 * tau;
	double h10p = 3 * tau2 - 4 * tau + 1;
	double h01p = -6 * tau2 + 6 * tau;
	double h11p = 3 * tau2 - 2 * tau;
	
	Vec3 v = h00p * n0.pos + h10p * h * n0.vel + h01p * n1.pos + h11p * h * n1.vel;
	v = v / h;
	
	return StateVector{p, v};
}