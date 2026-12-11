// frame.h
#ifndef FRAME_H
#define FRAME_H

#include "core/mat3.h"
#include "core/vec3.h"
#include "env/solar_system.h"
#include "env/body.h"

struct Frame {
	double t = 0.0;
	Vec3 r0, v0; // Origin Vectors in ICRF
	Mat3 rot; // ICRF -> Frame
	Vec3 omega;
	
	Vec3 positionToFrame(Vec3 r) const { return rot * (r - r0); }
	Vec3 positionFromFrame(Vec3 rp) const { return r0 + rot.transpose() * rp; }
	Vec3 directionToFrame(Vec3 d) const { return rot * d; }
	Vec3 directionFromFrame(Vec3 dp) const { return rot.transpose() * dp; }
	
	StateVector stateToFrame(const StateVector& s) const {
		Vec3 rel_r = s.position - r0;
		Vec3 rel_v = s.velocity - v0;
		rel_v = rel_v - omega.cross(rel_r);
		
		return StateVector{rot * rel_r, rot * rel_v};
	}

	StateVector stateFromFrame(const StateVector& sp) const {
		Mat3 rotT = rot.transpose();
		Vec3 rel_r = rotT * sp.position;
		Vec3 v = v0 + rotT * sp.velocity + omega.cross(rel_r);
		
		return StateVector{r0 + rel_r, v};
	}	
};

inline Frame attachChild(const Frame& parent, Vec3 offset, Mat3 R_child_parent) {
	Frame child;	
	child.t = parent.t;
	
	StateVector origin = parent.stateFromFrame(StateVector{offset, Vec3(0.0, 0.0, 0.0)});
	child.r0 = origin.position;
	child.v0 = origin.velocity;
	
	child.rot = R_child_parent * parent.rot;
	child.omega = parent.omega;
	return child;
}

#endif