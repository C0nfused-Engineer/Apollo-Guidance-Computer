// diagnostics.h
#ifndef DIAGNOSTICS_H
#define DIAGNOSTICS_H

#include "env/solar_system.h"
#include "core/vec3.h"

double totalEnergy(const SolarSystem& s, const std::vector<BodyState>& states);
Vec3 totalLinearMomentum(const SolarSystem& s, const std::vector<BodyState>& states);
Vec3 totalAngularMomentum(const SolarSystem& s, const std::vector<BodyState>& states);
double energyError(double E, double E0);
double angMomentError(const Vec3& L, const Vec3& L0);
double linMomentError(const Vec3& P, const Vec3& P0, const SolarSystem& s, const std::vector<BodyState>& states);

#endif