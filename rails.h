// rails.h
#ifndef RAILS_H
#define RAILS_H

#include <vector>

struct Sample {
	Vec3 pos;
	Vec3 vel;
};

struct Track {
	std::vector<Sample> samples;
	int stride;
	long long firstStep;
};

struct Rails {
	SolarSystem sys;
	double dt;
	double t0;
	long long headStep;
	std::vector<Track> tracks;
};

#endif