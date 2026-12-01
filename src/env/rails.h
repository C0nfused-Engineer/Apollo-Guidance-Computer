// rails.h
#ifndef RAILS_H
#define RAILS_H

#include <vector>
#include <utility>
#include "core/vec3.h"
#include "env/solar_system.h"
#include "env/integrators.h"
#include "core/constants.h"

struct Sample {
	Vec3 pos;
	Vec3 vel;
};

struct Track {
	std::vector<Sample> samples;
	int stride = 0;
	long long firstStep = 0;
};

struct Rail {
	SolarSystem sys;
	std::vector<Track> tracks;
	
	long long stepsAhead;
	long long stepsBehind;
	
	explicit Rail(SolarSystem s) : sys(std::move(s)) {
		if(s.dt <= 0) {
			throw std::invalid_argument("must set system dt before generating rails");
		}
		
		stepsAhead = 2 * std::llround(constants::julian_sec_year / s.dt);
		stepsBehind = -1 * std::llround(constants::julian_sec_year / s.dt);
	}
};

#endif