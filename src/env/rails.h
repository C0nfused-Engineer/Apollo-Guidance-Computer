// rails.h
#ifndef RAILS_H
#define RAILS_H

#include <vector>
#include <utility>
#include "core/vec3.h"
#include "env/solar_system.h"
#include "env/integrators.h"

struct Sample {
	Vec3 pos;
	Vec3 vel;
};

struct Track {
	std::vector<Sample> samples;
	int stride = 0;
	long long firstStep = 0;
};

struct Rails {
	SolarSystem sys;
	// Read dt from sys
	// Read t0 from sys
	std::vector<Track> tracks;
	
	Rails(SolarSystem s) : sys(std::move(s)) {}
};

#endif