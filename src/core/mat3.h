// mat3.h
#ifndef MAT3_H
#define MAT3_H

#include <stdexcept>
#include <cstddef>
#include <string>
#include <cmath>
#include "core/vec3.h"

struct Mat3 {
	public:
		// Constructor
		Mat3() {
			m[0][0] = 1.0; m[0][1] = 0.0; m[0][2] = 0.0;
			m[1][0] = 0.0; m[1][1] = 1.0; m[1][2] = 0.0;
			m[2][0] = 0.0; m[2][1] = 0.0; m[2][2] = 1.0;
		}
		
		Mat3(const Vec3& a, const Vec3& b, const Vec3& c) {
			// Vectors are rows of matrix
			m[0][0] = a.x(); m[0][1] = a.y(); m[0][2] = a.z();
			m[1][0] = b.x(); m[1][1] = b.y(); m[1][2] = b.z();
			m[2][0] = c.x(); m[2][1] = c.y(); m[2][2] = c.z();
		}
		
		
		// Direct Access
		double at(size_t row, size_t col) const {
			if(row > 2 || col > 2) throw std::out_of_range("3x3 matrix out of range");
			return m[row][col];
		}
		
		Vec3 row(size_t r) const {
			if(r > 2) throw std::out_of_range("3x3 matrix row out of range");
			return Vec3(m[r][0], m[r][1], m[r][2]);			
		}
		
		Vec3 column(size_t col) const {
			if(col > 2) throw std::out_of_range("3x3 matrix column out of range");
			return Vec3(m[0][col], m[1][col], m[2][col]);
		}
		
		Mat3 transpose() const {
			return Mat3(column(0), column(1), column(2));
		}
		
		std::string toString() const {
			return row(0).toString() + ",\n" + row(1).toString() + ",\n" + row(2).toString();
		}
		
		// Operator Overloading
		Mat3 operator*(const Mat3& rhs) const {
			Vec3 a(fastRow(0).dot(rhs.fastColumn(0)), fastRow(0).dot(rhs.fastColumn(1)), fastRow(0).dot(rhs.fastColumn(2)));
			Vec3 b(fastRow(1).dot(rhs.fastColumn(0)), fastRow(1).dot(rhs.fastColumn(1)), fastRow(1).dot(rhs.fastColumn(2)));
			Vec3 c(fastRow(2).dot(rhs.fastColumn(0)), fastRow(2).dot(rhs.fastColumn(1)), fastRow(2).dot(rhs.fastColumn(2)));
			
			return Mat3(a, b, c);
		}
		
		Vec3 operator*(const Vec3& rhs) const {
			return Vec3(fastRow(0).dot(rhs), fastRow(1).dot(rhs), fastRow(2).dot(rhs));
		}
	
	private:
		double m[3][3];
		
		Vec3 fastRow(size_t r) const {
			return Vec3(m[r][0], m[r][1], m[r][2]);			
		}
		
		Vec3 fastColumn(size_t col) const {
			return Vec3(m[0][col], m[1][col], m[2][col]);
		}
};

inline Mat3 rotX(double theta) {
	double c = std::cos(theta);
	double s = std::sin(theta);
	
	return Mat3(Vec3(1.0, 0.0, 0.0), Vec3(0.0, c, s), Vec3(0.0, -s, c));
}

inline Mat3 rotY(double theta) {
	double c = std::cos(theta);
	double s = std::sin(theta);
	
	return Mat3(Vec3(c, 0.0, -s), Vec3(0.0, 1.0, 0.0), Vec3(s, 0.0, c));
}

inline Mat3 rotZ(double theta) {
	double c = std::cos(theta);
	double s = std::sin(theta);
	
	return Mat3(Vec3(c, s, 0.0), Vec3(-s, c, 0.0), Vec3(0.0, 0.0, 1.0));
}

#endif