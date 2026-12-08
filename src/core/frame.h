// frame.h
#ifndef FRAME_H
#define FRAME_H

#include "cpre/mat3.h"
#include "core/vec3.h"
#include "env/solar_system.h"

struct Frame {
	double t = 0.0;
	Vec3 r0, v0; // Origin Vectors in ICRF
	Mat3 rot; // ICRF -> Frame
	Vec3 omega;
};

inline Vec3 positionToFrame(const Frame& f, Vec3 r) {
	return f.rot * (r - f.r0);
}
	
inline BodyState stateToFrame(const Frame& f, const BodyState& s) {
	Vec3 rel_r = s.position - f.r0;
	Vec3 rel_v = s.velocity - f.v0;
	rel_v = rel_v - f.omega.cross(rel_r);
	
	return BodyState{f.rot * rel_r, f.rot * rel_v};
}

inline Vec3 positionFromFrame(const Frame& f, Vec3 rp) {
	return f.r0 + f.rot.transpose() * rp;
}

inline BodyState stateFromFrame(const Frame& f, const BodyState& sp) {
	Vec3 rel_r = f.rot.transpose() * sp.position;
	Vec3 v = f.v0 + f.rot.transpose() * sp.velocity + f.omega.cross(rel_r);
	
	return BodyState{f.r0 + rel_r, v};
}

inline Vec3 directionToFrame(const Frame& f, Vec3 d) { return f.rot * d; }
inline Vec3 directionFromFrame(const Frame& f, Vec3 dp) { return f.rot.transpose() * dp; }

inline Frame attachChild(const Frame& parent, Vec3 offset, Mat3 R_child_parent) {
	Frame child;
	child.t = parent.t;
	
	BodyState origin = stateFromFrame(parent, BodyState{offset, Vec3(0.0, 0.0, 0.0)});
	child.r0 = origin.position;
	child.v0 = origin.velocity;
	
	child.rot = R_child_parent * parent.rot;
	child.omega = parent.omega;
	return child;
}

#endif