// gravity.h
#ifndef GRAVITY_H
#define GRAVITY_H

#include "env/solar_system.h"
#include "env/body.h"

std::vector<BodyState> gravitation(const SolarSystem& s, const std::vector<BodyState>& state);

#endif