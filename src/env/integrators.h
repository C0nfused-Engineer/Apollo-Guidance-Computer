// integrators.h
#ifndef INTEGRATORS_H
#define INTEGRATORS_H

#include <vector>
#include "env/body.h"
#include "env/solar_system.h"

std::vector<BodyState> lfDKDIntegrator(const SolarSystem& sol, const std::vector<BodyState>& states, double dt);
std::vector<BodyState> yoshida4(const SolarSystem& sol, const std::vector<BodyState>& state, double dt);

#endif