// state.h
#ifndef STATE_H
#define STATE_H

#include "core/vec3.h"

struct StateVector {
	Vec3 position; // holds position in state, and velocity in derivative
	Vec3 velocity; // holds velocity in state, and acceleration in derivative
	
	StateVector operator+(const StateVector& b) const {
		return StateVector{position + b.position, velocity + b.velocity};
	}
	
	StateVector& operator+=(const StateVector& b) {
		position += b.position;
		velocity += b.velocity;
		return *this;
	}
	
	StateVector operator-(const StateVector& b) const {
		return StateVector{position - b.position, velocity - b.velocity};
	}
	
	StateVector& operator-=(const StateVector& b) {
		position -= b.position;
		velocity -= b.velocity;
		return *this;
	}

	
	StateVector operator*(double s) const {
		return StateVector{s * position, s * velocity};
	}
	
	StateVector& operator*=(double s) {
		position *= s;
		velocity *= s;
		return *this;
	}
};

#endif