// test_int_math.cpp
#include "test.h"
#include "core/int_math.h"

TEST(divide0_throw) {
	bool thrown = false;
	try {
		floorDiv(12, 0);
	} catch (const std::invalid_argument& e) {
		thrown = true;
	}
	
	CHECK(thrown);
}

TEST(mod0_throw) {
	bool thrown = false;
	try {
		floorMod(12, 0);
	} catch (const std::invalid_argument& e) {
		thrown = true;
	}
	
	CHECK(thrown);
}

TEST(divide_16_table) {
	CHECK(floorDiv(-17, 16) == -2);
	CHECK(floorDiv(-16, 16) == -1);
	CHECK(floorDiv(-1, 16) == -1);
	CHECK(floorDiv(0, 16) == 0);
	CHECK(floorDiv(1, 16) == 0);
	CHECK(floorDiv(15, 16) == 0);
	CHECK(floorDiv(16, 16) == 1);
}

TEST(mod_16_table) {
	CHECK(floorMod(-17, 16) == 15);
	CHECK(floorMod(-16, 16) == 0);
	CHECK(floorMod(-1, 16) == 15);
	CHECK(floorMod(0, 16) == 0);
	CHECK(floorMod(1, 16) == 1);
	CHECK(floorMod(15, 16) == 15);
	CHECK(floorMod(16, 16) == 0);
}

TEST(divisor_1) {
	CHECK(floorDiv(-5, 1) == -5);
	CHECK(floorMod(-5, 1) == 0);
	CHECK(floorDiv(7, 1) == 7);
	CHECK(floorMod(7, 1) == 0);
}

TEST(floor_identity) {
	for(long long d = 1; d <= 20; d++) {
		for(long long n = -100; n <= 100; n++) {
			const long long q = floorDiv(n, d);
			const long long r = floorMod(n, d);

			CHECK(q * d + r == n);     // the two functions agree
			CHECK(r >= 0 && r < d);    // remainder always in [0, d)
		}
	}
}