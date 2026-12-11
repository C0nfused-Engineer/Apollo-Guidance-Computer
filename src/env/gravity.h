// gravity.h
#ifndef GRAVITY_H
#define GRAVITY_H

#include "env/solar_system.h"
#include "env/body.h"

std::vector<StateVector> gravitation(const SolarSystem& s, const std::vector<StateVector>& state);

#endif