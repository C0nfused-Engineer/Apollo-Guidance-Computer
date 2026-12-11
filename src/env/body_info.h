// body_info.h
#ifndef BODY_INFO_H
#define BODY_INFO_H

#include <limits>
#include <string>
#include "core/vec3.h"

constexpr int noVal = -1;

struct J2 {
	Vec3 poleVec;
	double j2Coefficient = noVal;
	double j2 = noVal;
	double referenceRadius = noVal;
};

struct Rotation {};

struct Shape {};

struct Atmosphere {};

struct Radiation {};


struct BodyInfo {
	std::string name;
	int naifId = noVal;
	int parentIndex = noVal;
	double mu = std::numeric_limits<double>::quiet_NaN(); // m3/s2
	double radius = std::numeric_limits<double>::quiet_NaN(); // mean, m
	
	std::optional<J2> j2;
	std::optional<Rotation> rot;
	std::optional<Shape> geo;
	std::optional<Atmosphere> atm;
	std::optional<Radiation> rad;
};

#endif