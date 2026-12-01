#include "test.h"

TEST(arithmetic_works) {
	CHECK(2 + 2 == 4);
	CHECK_NEAR(0.1 + 0.2, 0.3, 1e-12);
}