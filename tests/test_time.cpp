// test_time.cpp
#include "test.h"
#include "core/sim_time.h"

TEST(tdb_epoch) {
	CHECK(TDBFromGregorian(2000, 1, 1, 12, 0, 0) == 0);
	CHECK(TDBFromGregorian(2000, 1, 1, 0, 0, 0) == -43200);
}

TEST(tdb_year_boundary) {
	CHECK(TDBFromGregorian(1999, 12, 31, 12, 0, 0) == -86400);
}

TEST(tdb_leap_2000) {
	CHECK(TDBFromGregorian(2000, 3, 1, 12, 0, 0) == 5184000);
}

TEST(tdb_1950) {
	CHECK(TDBFromGregorian(1950, 1, 1, 0, 0, 0) == -1577880000);
}

TEST(tdb_not_leap_2100) {
	CHECK(TDBFromGregorian(2100, 3, 1, 12, 0, 0) - TDBFromGregorian(2100, 2, 28, 12, 0, 0) == 86400);
}

TEST(is_leap_rules) {
	CHECK(isLeap(1900) == false);
	CHECK(isLeap(1952) == true);
	CHECK(isLeap(2000) == true);
	CHECK(isLeap(2023) == false);
	CHECK(isLeap(2024) == true);
	CHECK(isLeap(2100) == false);
}