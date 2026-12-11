// integrators.h
#ifndef INTEGRATORS_H
#define INTEGRATORS_H

#include <vector>
#include "env/body_info.h"
#include "env/solar_system.h"

std::vector<StateVector> lfDKDIntegrator(const SolarSystem& sol, const std::vector<StateVector>& states, double dt);
std::vector<StateVector> yoshida4(const SolarSystem& sol, const std::vector<StateVector>& state, double dt);

#endif