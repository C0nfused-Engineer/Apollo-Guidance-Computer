// body_info.h
#ifndef BODY_INFO_H
#define BODY_INFO_H

#include <limits>
#include <optional>
#include <string>
#include "core/vec3.h"

constexpr int noParent = -1;

// J2 oblateness about a fixed pole. Present only for bodies with a j2 line.
struct Oblateness {
	Vec3 poleVec;                                                          // unit pole, ICRF
	double j2 = std::numeric_limits<double>::quiet_NaN();                  // dimensionless
	double referenceRadius = std::numeric_limits<double>::quiet_NaN();     // m
	double j2Coefficient = std::numeric_limits<double>::quiet_NaN();       // 1.5 * j2 * mu * R^2, m5/s2
};

struct Rotation {};

struct Shape {};

struct Atmosphere {};

struct Radiation {};


struct BodyInfo {
	std::string name;
	int naifId = -1;
	int parentIndex = noParent;
	double mu = std::numeric_limits<double>::quiet_NaN(); // m3/s2
	double radius = std::numeric_limits<double>::quiet_NaN(); // mean, m

	std::optional<Oblateness> oblateness;
	std::optional<Rotation> rot;
	std::optional<Shape> shape;
	std::optional<Atmosphere> atm;
	std::optional<Radiation> rad;
};

#endif
