// diagnostics.h
#ifndef DIAGNOSTICS_H
#define DIAGNOSTICS_H

#include "env/solar_system.h"
#include "env/body_info.h"
#include "core/vec3.h"
#include "env/rails.h"

struct RailError {
	double maxPosErr = 0.0;
	double avgPosErr = 0.0;
	double maxVelErr = 0.0;
	double avgVelErr = 0.0;
	long long maxPosStep = 0;
	double maxSampleErr = 0.0;
};

double totalEnergy(const SolarSystem& s, const std::vector<StateVector>& states);
Vec3 totalLinearMomentum(const SolarSystem& s, const std::vector<StateVector>& states);
Vec3 totalAngularMomentum(const SolarSystem& s, const std::vector<StateVector>& states);
double energyError(double E, double E0);
double angMomentError(const Vec3& L, const Vec3& L0);
double linMomentError(const Vec3& P, const Vec3& P0, const SolarSystem& s, const std::vector<StateVector>& states);
std::vector<RailError> verifyRails(const Rail& r, long long start, const std::vector<StateVector>& init, long long window);
#endif