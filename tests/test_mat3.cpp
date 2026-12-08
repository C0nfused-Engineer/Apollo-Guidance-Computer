// test_mat3.cpp
#include <cmath>
#include <stdexcept>
#include "test.h"
#include "core/constants.h"
#include "core/vec3.h"
#include "core/mat3.h"

// Exact element-by-element comparison
static bool sameMat(const Mat3& a, const Mat3& b) {
	for(size_t i = 0; i < 3; i++) {
		for(size_t j = 0; j < 3; j++) {
			if(a.at(i, j) != b.at(i, j)) return false;
		}
	}
	return true;
}

// Largest element difference
static double maxDiff(const Mat3& a, const Mat3& b) {
	double worst = 0.0;
	for(size_t i = 0; i < 3; i++) {
		for(size_t j = 0; j < 3; j++) {
			double d = std::fabs(a.at(i, j) - b.at(i, j));
			if(d > worst) worst = d;
		}
	}
	return worst;
}

static double det(const Mat3& a) {
	return a.row(0).dot(a.row(1).cross(a.row(2)));
}

// Non-symmetric, so a swapped index or a missing transpose shows up
static Mat3 matA() { return Mat3(Vec3(1, 2, 3), Vec3(4, 5, 6), Vec3(7, 8, 10)); }
static Mat3 matB() { return Mat3(Vec3(2, 0, 1), Vec3(1, 3, 0), Vec3(0, 1, 4)); }

// A spread of angles: zero, small, negative, past 2*pi
static const double testAngles[] = {0.0, 1e-8, 0.3, -1.2, 2.5, constants::pi, -4.0, 7.1};

// ------------------------------------------------------------ construction and access

TEST(mat3_default_is_identity) {
	Mat3 I;
	for(size_t i = 0; i < 3; i++) {
		for(size_t j = 0; j < 3; j++) {
			CHECK(I.at(i, j) == (i == j ? 1.0 : 0.0));
		}
	}
}

TEST(mat3_vectors_are_rows) {
	Mat3 a = matA();
	CHECK(a.at(0, 1) == 2.0);   // row 0, column 1
	CHECK(a.at(1, 0) == 4.0);   // row 1, column 0
	CHECK(a.at(2, 2) == 10.0);
	CHECK(a.row(1).x() == 4.0 && a.row(1).y() == 5.0 && a.row(1).z() == 6.0);
	CHECK(a.column(1).x() == 2.0 && a.column(1).y() == 5.0 && a.column(1).z() == 8.0);
}

TEST(mat3_access_out_of_range_throws) {
	Mat3 a = matA();
	bool atRow = false, atCol = false, rowThrew = false, colThrew = false;
	try { a.at(3, 0); } catch (const std::out_of_range& e) { atRow = true; }
	try { a.at(0, 3); } catch (const std::out_of_range& e) { atCol = true; }
	try { a.row(3); } catch (const std::out_of_range& e) { rowThrew = true; }
	try { a.column(3); } catch (const std::out_of_range& e) { colThrew = true; }

	CHECK(atRow);
	CHECK(atCol);
	CHECK(rowThrew);
	CHECK(colThrew);

	// Index 2 is the last valid one and must not throw
	bool lastThrew = false;
	try { a.row(2); a.column(2); a.at(2, 2); } catch (const std::exception& e) { lastThrew = true; }
	CHECK(lastThrew == false);
}

// ------------------------------------------------------------ products and transpose

TEST(mat3_times_vec_hand_values) {
	Vec3 v = matA() * Vec3(1, -1, 2);
	CHECK(v.x() == 5.0);
	CHECK(v.y() == 11.0);
	CHECK(v.z() == 19.0);
}

TEST(mat3_times_mat3_hand_values) {
	Mat3 expected(Vec3(4, 9, 13), Vec3(13, 21, 28), Vec3(22, 34, 47));
	CHECK(sameMat(matA() * matB(), expected));

	// Not commutative: B * A is different
	CHECK(!sameMat(matB() * matA(), expected));
}

TEST(mat3_identity_is_neutral) {
	Mat3 I;
	CHECK(sameMat(I * matA(), matA()));
	CHECK(sameMat(matA() * I, matA()));

	Vec3 v(3.5, -2.0, 7.25);
	Vec3 w = I * v;
	CHECK(w.x() == v.x() && w.y() == v.y() && w.z() == v.z());
}

TEST(mat3_transpose) {
	Mat3 expected(Vec3(1, 4, 7), Vec3(2, 5, 8), Vec3(3, 6, 10));
	CHECK(sameMat(matA().transpose(), expected));
	CHECK(sameMat(matA().transpose().transpose(), matA()));

	// (AB)^T = B^T A^T
	CHECK(sameMat((matA() * matB()).transpose(), matB().transpose() * matA().transpose()));
}

TEST(mat3_associative_with_vector) {
	// (A * B) * v == A * (B * v); exact here because everything is small integers
	Vec3 v(1, -2, 3);
	Vec3 left = (matA() * matB()) * v;
	Vec3 right = matA() * (matB() * v);
	CHECK(left.x() == right.x() && left.y() == right.y() && left.z() == right.z());
}

// ------------------------------------------------------------ elementary rotations

TEST(mat3_rot_zero_is_identity) {
	Mat3 I;
	CHECK(sameMat(rotX(0.0), I));
	CHECK(sameMat(rotY(0.0), I));
	CHECK(sameMat(rotZ(0.0), I));
}

TEST(mat3_rot_frame_convention_signs) {
	// Frame (passive) convention: rotating the axes by +90 deg makes fixed
	// vectors appear to turn by -90 deg. These pin down every sign.
	const double q = constants::pi / 2.0;
	const double tol = 1e-15;

	Vec3 a = rotZ(q) * Vec3(1, 0, 0);      // x -> -y
	CHECK_NEAR(a.x(), 0.0, tol);
	CHECK_NEAR(a.y(), -1.0, tol);
	CHECK_NEAR(a.z(), 0.0, tol);

	Vec3 b = rotX(q) * Vec3(0, 1, 0);      // y -> -z
	CHECK_NEAR(b.x(), 0.0, tol);
	CHECK_NEAR(b.y(), 0.0, tol);
	CHECK_NEAR(b.z(), -1.0, tol);

	Vec3 c = rotY(q) * Vec3(0, 0, 1);      // z -> -x
	CHECK_NEAR(c.x(), -1.0, tol);
	CHECK_NEAR(c.y(), 0.0, tol);
	CHECK_NEAR(c.z(), 0.0, tol);
}

TEST(mat3_rot_leaves_own_axis) {
	// Each rotation leaves its own axis exactly unchanged
	for(double t : testAngles) {
		Vec3 x = rotX(t) * Vec3(1, 0, 0);
		Vec3 y = rotY(t) * Vec3(0, 1, 0);
		Vec3 z = rotZ(t) * Vec3(0, 0, 1);
		CHECK(x.x() == 1.0 && x.y() == 0.0 && x.z() == 0.0);
		CHECK(y.x() == 0.0 && y.y() == 1.0 && y.z() == 0.0);
		CHECK(z.x() == 0.0 && z.y() == 0.0 && z.z() == 1.0);
	}
}

TEST(mat3_rot_orthonormal) {
	// R * R^T = I and det(R) = +1 (a rotation, not a reflection)
	Mat3 I;
	for(double t : testAngles) {
		for(const Mat3& r : {rotX(t), rotY(t), rotZ(t)}) {
			CHECK(maxDiff(r * r.transpose(), I) < 1e-15);
			CHECK(maxDiff(r.transpose() * r, I) < 1e-15);
			CHECK_NEAR(det(r), 1.0, 1e-15);
		}
	}
}

TEST(mat3_rot_inverse_is_negative_angle) {
	for(double t : testAngles) {
		CHECK(maxDiff(rotX(-t), rotX(t).transpose()) < 1e-15);
		CHECK(maxDiff(rotY(-t), rotY(t).transpose()) < 1e-15);
		CHECK(maxDiff(rotZ(-t), rotZ(t).transpose()) < 1e-15);
	}
}

TEST(mat3_rot_angles_add) {
	// Rotations about the same axis compose by adding angles
	for(double a : testAngles) {
		for(double b : {0.7, -2.1}) {
			CHECK(maxDiff(rotX(a) * rotX(b), rotX(a + b)) < 1e-14);
			CHECK(maxDiff(rotY(a) * rotY(b), rotY(a + b)) < 1e-14);
			CHECK(maxDiff(rotZ(a) * rotZ(b), rotZ(a + b)) < 1e-14);
		}
	}
}

TEST(mat3_rot_full_turn) {
	Mat3 I;
	CHECK(maxDiff(rotZ(constants::pi2), I) < 1e-15);
	CHECK(maxDiff(rotX(constants::pi2), I) < 1e-15);
	CHECK(maxDiff(rotY(constants::pi2), I) < 1e-15);
}

TEST(mat3_rot_preserves_length_and_dot) {
	Vec3 u(3.0, -4.0, 12.0);   // length 13
	Vec3 v(-1.5, 2.0, 0.5);
	for(double t : testAngles) {
		Mat3 r = rotZ(t) * rotX(0.4) * rotY(t);
		CHECK_NEAR((r * u).mag(), 13.0, 1e-13);
		CHECK_NEAR((r * u).dot(r * v), u.dot(v), 1e-13);
	}
}

TEST(mat3_rot_order_matters) {
	// Rotations about different axes don't commute
	CHECK(maxDiff(rotX(0.5) * rotZ(0.5), rotZ(0.5) * rotX(0.5)) > 0.01);
}

TEST(mat3_iau_pole_construction) {
	// The IAU body-fixed rotation R3(W) R1(90 - dec) R3(90 + ra) must send the
	// pole direction (ra, dec) to the body's z-axis, whatever W is.
	// Values are Mars' pole at J2000.
	const double ra = 317.68143 * constants::deg_to_rad;
	const double dec = 52.88650 * constants::deg_to_rad;
	const double W = 176.630 * constants::deg_to_rad;

	Mat3 r = rotZ(W) * rotX(constants::pi / 2.0 - dec) * rotZ(constants::pi / 2.0 + ra);
	Vec3 pole(std::cos(dec) * std::cos(ra), std::cos(dec) * std::sin(ra), std::sin(dec));
	Vec3 z = r * pole;

	CHECK_NEAR(z.x(), 0.0, 1e-15);
	CHECK_NEAR(z.y(), 0.0, 1e-15);
	CHECK_NEAR(z.z(), 1.0, 1e-15);

	// Rows of R are the body's axes written in ICRF: row 2 is the pole itself,
	// and row 0 (the prime meridian) lies in the equator, perpendicular to it
	CHECK_NEAR(r.row(0).dot(pole), 0.0, 1e-15);
	CHECK_NEAR(r.row(2).dot(pole), 1.0, 1e-15);
}

TEST(mat3_to_string_runs) {
	std::string s = matA().toString();
	CHECK(!s.empty());
}