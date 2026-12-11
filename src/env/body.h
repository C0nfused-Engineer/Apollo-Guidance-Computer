// body.h
#ifndef BODY_H
#define BODY_H

#include <string>
#include "core/vec3.h"

constexpr int noVal = -1;

struct Gravity {
	double mu = std::numeric_limits<double>::quiet_NaN(); // m3/s2
	Vec3 poleVec;
	double j2Coefficient = noVal;
	double j2 = noVal;
	double referenceRadius = noVal;
};

struct Rotation {};

struct Geometry {
	double radius = std::numeric_limits<double>::quiet_NaN(); // mean, m
};

struct Atmosphere {};

struct Radiation {};


struct BodyInfo {
	std::string name;
	int naifId = noVal;
	int parentIndex = noVal;
	
	Gravity* grav = nullptr;
	Rotation* rot = nullptr;
	Geometry* geo = nullptr;
	Atmosphere* atmos = nullptr;
	Radiation* radi = nullptr;
};

struct BodyState {
	Vec3 position; // holds position in state, and velocity in derivative
	Vec3 velocity; // holds velocity in state, and acceleration in derivative
	
	BodyState operator+(const BodyState& b) const {
		return BodyState{position + b.position, velocity + b.velocity};
	}
	
	BodyState& operator+=(const BodyState& b) {
		position += b.position;
		velocity += b.velocity;
		return *this;
	}
	
	BodyState operator-(const BodyState& b) const {
		return BodyState{position - b.position, velocity - b.velocity};
	}
	
	BodyState& operator-=(const BodyState& b) {
		position -= b.position;
		velocity -= b.velocity;
		return *this;
	}

	
	BodyState operator*(double s) const {
		return BodyState{s * position, s * velocity};
	}
	
	BodyState& operator*=(double s) {
		position *= s;
		velocity *= s;
		return *this;
	}
};

#endif