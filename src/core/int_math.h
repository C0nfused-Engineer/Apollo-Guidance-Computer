// int_math.h
#ifndef INT_MATH_H
#define INT_MATH_H

#include <stdexcept>

inline long long floorDiv(long long numerator, long long denominator) {
	if(denominator == 0) {
		throw std::invalid_argument("divide by 0");
	}
	
	long long quotient = numerator / denominator;
	long long remainder = numerator % denominator;
	if(remainder < 0) {
		quotient -= 1;
	}
	
	return quotient;
}

inline long long floorMod(long long numerator, long long denominator) {
	if(denominator <= 0) {
		throw std::invalid_argument("divide by 0");
	}
	
	long long remainder = numerator % denominator;
	if(remainder < 0) {
		remainder = remainder + denominator;
	}
	
	return remainder;
}

#endif