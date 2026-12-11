// test_frame.cpp
#include <cmath>
#include "test.h"
#include "core/constants.h"
#include "core/vec3.h"
#include "core/mat3.h"
#include "core/frame.h"
#include "env/solar_system.h"

// ------------------------------------------------------------ helpers

static bool sameV(const Vec3& a, const Vec3& b) {
	return a.x() == b.x() && a.y() == b.y() && a.z() == b.z();
}

// |a - b| relative to the size of b (or absolute when b is ~0)
static double relErr(const Vec3& a, const Vec3& b) {
	double scale = b.mag();
	if(scale < 1.0) scale = 1.0;
	return (a - b).mag() / scale;
}

// A frame that moves and spins, built for any time t, the same way a
// body-fixed frame will be: R(t) = rotZ(w t + phase) * M, omega = w * (M's z-axis)
//   - origin moves in a straight line (Earth-ish speed)
//   - M tilts the spin axis away from ICRF z, so nothing lines up with ICRF
//   - w is large, so the spin term dominates the velocity
static const Vec3 testOriginP(1.2e9, -3.4e8, 5.6e8);
static const Vec3 testOriginV(2.9e4, -4.1e3, 1.7e3);
static const double testW = 2.0e-3;   // rad/s
static const double testPhase = 0.7;  // rad

static Mat3 testTilt() {
	return rotX(0.41) * rotZ(1.3);
}

static Frame spinningFrame(double t) {
	Frame f;
	f.t = t;
	f.r0 = testOriginP + t * testOriginV;
	f.v0 = testOriginV;
	f.rot = rotZ(testW * t + testPhase) * testTilt();
	f.omega = testW * testTilt().row(2);   // spin axis, written in ICRF
	return f;
}

// A point moving in a straight line in ICRF
static StateVector movingPoint(double t) {
	Vec3 p(1.2e9 + 7.0e6, -3.4e8 - 2.0e6, 5.6e8 + 4.0e6);
	Vec3 v(2.7e4, -3.0e3, 2.2e3);
	return StateVector{p + t * v, v};
}

// ------------------------------------------------------------ default frame

TEST(frame_default_is_icrf) {
	Frame f;
	Vec3 r(1.5e11, -2.0e10, 7.0e9);
	Vec3 v(-3.0e4, 1.2e3, 4.0e2);
	StateVector s{r, v};

	CHECK(sameV(f.positionToFrame(r), r));
	CHECK(sameV(f.positionFromFrame(r), r));
	CHECK(sameV(f.directionToFrame(v), v));
	CHECK(sameV(f.directionFromFrame(v), v));

	StateVector to = f.stateToFrame(s);
	StateVector from = f.stateFromFrame(s);
	CHECK(sameV(to.position, r) && sameV(to.velocity, v));
	CHECK(sameV(from.position, r) && sameV(from.velocity, v));
}

// ------------------------------------------------------------ round trips

TEST(frame_position_round_trip) {
	Frame f = spinningFrame(1234.5);
	Vec3 r(1.3e9, -2.9e8, 6.1e8);

	CHECK(relErr(f.positionFromFrame(f.positionToFrame(r)), r) < 1e-15);

	Vec3 rp(6.4e6, -1.1e6, 2.5e5);
	CHECK(relErr(f.positionToFrame(f.positionFromFrame(rp)), rp) < 1e-9); // big origin, small offset
}

TEST(frame_state_round_trip) {
	Frame f = spinningFrame(-987.25);
	StateVector s = movingPoint(-987.25);

	StateVector back = f.stateFromFrame(f.stateToFrame(s));
	CHECK(relErr(back.position, s.position) < 1e-15);
	CHECK(relErr(back.velocity, s.velocity) < 1e-12);

	StateVector sp{Vec3(6.4e6, -1.1e6, 2.5e5), Vec3(120.0, -7.5, 3.0)};
	StateVector again = f.stateToFrame(f.stateFromFrame(sp));
	CHECK(relErr(again.position, sp.position) < 1e-9);
	CHECK(relErr(again.velocity, sp.velocity) < 1e-9);
}

TEST(frame_position_matches_state) {
	// The position-only functions agree with the position part of the state functions
	Frame f = spinningFrame(55.0);
	StateVector s = movingPoint(55.0);
	StateVector sp{Vec3(6.4e6, -1.1e6, 2.5e5), Vec3(1.0, 2.0, 3.0)};

	CHECK(sameV(f.positionToFrame(s.position), f.stateToFrame(s).position));
	CHECK(relErr(f.positionFromFrame(sp.position), f.stateFromFrame(sp).position) < 1e-15);
}

// ------------------------------------------------------------ velocity (the omega term)

TEST(frame_velocity_to_frame_finite_difference) {
	// Convert a moving point at t - d and t + d, each with the frame built for
	// that time. The change in frame position must match the converted velocity.
	// A missing or wrong-signed omega x r term fails this by ~testW * 7e6 m.
	const double t = 300.0, d = 0.01;

	Vec3 pPlus = spinningFrame(t + d).stateToFrame(movingPoint(t + d)).position;
	Vec3 pMinus = spinningFrame(t - d).stateToFrame(movingPoint(t - d)).position;
	Vec3 fd = (pPlus - pMinus) / (2.0 * d);

	Vec3 vp = spinningFrame(t).stateToFrame(movingPoint(t)).velocity;
	CHECK(relErr(fd, vp) < 1e-6);
}

TEST(frame_velocity_from_frame_finite_difference) {
	// Same in the other direction: a point moving in the frame, converted to ICRF
	const double t = -450.0, d = 0.01;
	auto pointInFrame = [](double tt) {
		Vec3 p(6.4e6, -1.1e6, 2.5e5);
		Vec3 v(150.0, 80.0, -40.0);
		return StateVector{p + tt * v, v};
	};

	Vec3 pPlus = spinningFrame(t + d).stateFromFrame(pointInFrame(t + d)).position;
	Vec3 pMinus = spinningFrame(t - d).stateFromFrame(pointInFrame(t - d)).position;
	Vec3 fd = (pPlus - pMinus) / (2.0 * d);

	Vec3 v = spinningFrame(t).stateFromFrame(pointInFrame(t)).velocity;
	CHECK(relErr(fd, v) < 1e-6);
}

TEST(frame_point_fixed_in_spinning_frame) {
	// Earth-like: a point on the equator at rest in the rotating frame moves at
	// omega * a = 465.10 m/s in the inertial frame, eastward
	Frame f;
	f.rot = rotZ(0.0);
	f.omega = Vec3(0.0, 0.0, 7.292115e-5);

	StateVector s = f.stateFromFrame(StateVector{Vec3(6378137.0, 0.0, 0.0), Vec3()});
	CHECK_NEAR(s.velocity.mag(), 465.10, 0.01);
	CHECK_NEAR(s.velocity.y(), s.velocity.mag(), 1e-12);         // +y = east at lon 0
	CHECK_NEAR(s.velocity.dot(s.position), 0.0, 1e-6);           // perpendicular to r
	CHECK_NEAR(s.velocity.dot(f.omega), 0.0, 1e-18);             // perpendicular to omega

	// And the same point read back is at rest in the frame
	StateVector back = f.stateToFrame(s);
	CHECK(back.velocity.mag() < 1e-12);
}

TEST(frame_moving_origin_no_spin) {
	// With no rotation the conversion is a plain shift: v' = v - v0
	Frame f;
	f.r0 = testOriginP;
	f.v0 = testOriginV;
	StateVector s = movingPoint(0.0);

	StateVector sp = f.stateToFrame(s);
	CHECK(relErr(sp.position, s.position - testOriginP) < 1e-15);
	CHECK(relErr(sp.velocity, s.velocity - testOriginV) < 1e-15);
}

// ------------------------------------------------------------ directions

TEST(frame_directions_ignore_origin_and_spin) {
	Frame f = spinningFrame(42.0);
	Vec3 d(0.6, -0.8, 0.0);

	Vec3 dp = f.directionToFrame(d);
	CHECK(sameV(dp, f.rot * d));
	CHECK_NEAR(dp.mag(), 1.0, 1e-15);
	CHECK(relErr(f.directionFromFrame(dp), d) < 1e-15);

	// Sending a direction through the position formula is wrong, and this frame
	// is far enough away that it shows
	CHECK(relErr(f.positionToFrame(d), dp) > 1.0);
}

// ------------------------------------------------------------ frame to frame

TEST(frame_to_frame_through_icrf) {
	// A -> ICRF -> B -> ICRF -> A comes back to where it started
	Frame a = spinningFrame(100.0);
	Frame b;
	b.t = 100.0;
	b.r0 = Vec3(-7.0e10, 2.0e10, 1.0e9);
	b.v0 = Vec3(1.0e4, 2.0e4, -5.0e3);
	b.rot = rotY(-0.3) * rotX(1.1);
	b.omega = Vec3(1e-5, -2e-5, 3e-6);

	StateVector inA{Vec3(6.4e6, -1.1e6, 2.5e5), Vec3(150.0, 80.0, -40.0)};
	StateVector inB = b.stateToFrame(a.stateFromFrame(inA));
	StateVector backInA = a.stateToFrame(b.stateFromFrame(inB));

	CHECK(relErr(backInA.position, inA.position) < 1e-6);
	CHECK(relErr(backInA.velocity, inA.velocity) < 1e-6);
}

// ------------------------------------------------------------ attached child

TEST(frame_child_origin_is_zero_in_child) {
	Frame parent = spinningFrame(10.0);
	Vec3 offset(6.4e6, -1.1e6, 2.5e5);
	Frame child = attachChild(parent, offset, rotX(0.2) * rotZ(-0.9));

	StateVector inChild = child.stateToFrame(StateVector{child.r0, child.v0});
	CHECK(inChild.position.mag() < 1e-6);
	CHECK(inChild.velocity.mag() < 1e-9);

	CHECK(child.t == parent.t);
	CHECK(sameV(child.omega, parent.omega));
}

TEST(frame_child_origin_is_fixed_point_of_parent) {
	// The child's origin moves exactly like a point at rest at `offset` in the parent
	Frame parent = spinningFrame(10.0);
	Vec3 offset(6.4e6, -1.1e6, 2.5e5);
	Frame child = attachChild(parent, offset, rotX(0.2));

	StateVector fixed = parent.stateFromFrame(StateVector{offset, Vec3()});
	CHECK(sameV(child.r0, fixed.position));
	CHECK(sameV(child.v0, fixed.velocity));
}

TEST(frame_child_rotation_order) {
	// child.rot goes ICRF -> parent -> child, so a direction in the child equals
	// the fixed rotation applied to the same direction in the parent
	Frame parent = spinningFrame(10.0);
	Mat3 fixedRot = rotX(0.2) * rotZ(-0.9);
	Frame child = attachChild(parent, Vec3(1.0, 2.0, 3.0), fixedRot);

	Vec3 d(0.0, 0.6, 0.8);
	Vec3 viaParent = fixedRot * parent.directionToFrame(d);
	CHECK(relErr(child.directionToFrame(d), viaParent) < 1e-15);
}

TEST(frame_child_point_agrees_with_parent) {
	// A point given in the child frame lands at the same ICRF state as the same
	// point given in the parent frame
	Frame parent = spinningFrame(-20.0);
	Vec3 offset(6.4e6, -1.1e6, 2.5e5);
	Mat3 fixedRot = rotY(0.5) * rotZ(1.7);
	Frame child = attachChild(parent, offset, fixedRot);

	StateVector inChild{Vec3(100.0, -50.0, 1000.0), Vec3(3.0, 4.0, -5.0)};
	StateVector inParent{offset + fixedRot.transpose() * inChild.position,
	                   fixedRot.transpose() * inChild.velocity};

	StateVector a = child.stateFromFrame(inChild);
	StateVector b = parent.stateFromFrame(inParent);
	CHECK(relErr(a.position, b.position) < 1e-15);
	CHECK(relErr(a.velocity, b.velocity) < 1e-12);
}

TEST(frame_child_velocity_finite_difference) {
	// The attached child obeys the same velocity check as any frame
	const double t = 75.0, d = 0.01;
	Vec3 offset(6.4e6, -1.1e6, 2.5e5);
	Mat3 fixedRot = rotX(-0.6);

	auto childAt = [&](double tt) { return attachChild(spinningFrame(tt), offset, fixedRot); };

	Vec3 pPlus = childAt(t + d).stateToFrame(movingPoint(t + d)).position;
	Vec3 pMinus = childAt(t - d).stateToFrame(movingPoint(t - d)).position;
	Vec3 fd = (pPlus - pMinus) / (2.0 * d);

	Vec3 vp = childAt(t).stateToFrame(movingPoint(t)).velocity;
	CHECK(relErr(fd, vp) < 1e-6);
}