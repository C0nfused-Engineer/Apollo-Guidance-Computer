// test_time_calendar.cpp - calendar helpers, input validation, and GregorianFromTDB
#include <cmath>
#include <limits>
#include <stdexcept>
#include "test.h"
#include "core/sim_time.h"

// True when the call throws std::invalid_argument
template <typename F>
static bool throwsInvalid(F f) {
	try { f(); } catch (const std::invalid_argument& e) { return true; }
	return false;
}

static bool sameDate(const TimeStamp& t, int y, int mo, int d, int h, int mi) {
	return t.year == y && t.month == mo && t.day == d && t.hr == h && t.min == mi;
}

// Small deterministic generator so the sweeps are repeatable
static double lcgNext(unsigned long long& state) {
	state = state * 6364136223846793005ULL + 1442695040888963407ULL;
	return static_cast<double>(state >> 11) / 9007199254740992.0; // [0, 1)
}

// ------------------------------------------------------------ helpers

TEST(calendar_year_length) {
	CHECK(yearLength(2000) == 366);
	CHECK(yearLength(1900) == 365);
	CHECK(yearLength(2024) == 366);
	CHECK(yearLength(2023) == 365);
}

TEST(calendar_month_length) {
	const int normal[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	for(int m = 1; m <= 12; m++) {
		CHECK(monthLength(m, 2023) == normal[m - 1]);
	}
	CHECK(monthLength(2, 2024) == 29);
	CHECK(monthLength(2, 2000) == 29);
	CHECK(monthLength(2, 1900) == 28);
	CHECK(monthLength(2, 2100) == 28);
}

TEST(calendar_month_length_bad_month_throws) {
	CHECK(throwsInvalid([] { monthLength(0, 2000); }));
	CHECK(throwsInvalid([] { monthLength(13, 2000); }));
	CHECK(throwsInvalid([] { monthLength(-1, 2000); }));
}

// ------------------------------------------------------------ forward validation

TEST(tdb_accepts_month_ends) {
	// Every month's last day is valid. Catches an off-by-one month index,
	// which checks January against February's 28 days.
	bool threw = false;
	try {
		for(int m = 1; m <= 12; m++) {
			TDBFromGregorian(2023, m, monthLength(m, 2023), 0, 0, 0.0);
		}
		TDBFromGregorian(2023, 1, 31, 0, 0, 0.0);
		TDBFromGregorian(2023, 12, 31, 23, 59, 59.999);
	} catch (const std::exception& e) {
		threw = true;
	}
	CHECK(threw == false);
}

TEST(tdb_feb29_leap_rules) {
	bool leapThrew = false;
	try { TDBFromGregorian(2000, 2, 29, 0, 0, 0.0); } catch (const std::exception& e) { leapThrew = true; }
	try { TDBFromGregorian(2024, 2, 29, 0, 0, 0.0); } catch (const std::exception& e) { leapThrew = true; }
	CHECK(leapThrew == false);

	CHECK(throwsInvalid([] { TDBFromGregorian(2100, 2, 29, 0, 0, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(1900, 2, 29, 0, 0, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 2, 29, 0, 0, 0.0); }));
}

TEST(tdb_rejects_bad_dates) {
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 0, 1, 0, 0, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 13, 1, 0, 0, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 1, 0, 0, 0, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 1, 32, 0, 0, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 2, 30, 0, 0, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 4, 31, 0, 0, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 1, -5, 0, 0, 0.0); }));
}

TEST(tdb_rejects_bad_times) {
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 6, 15, 24, 0, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 6, 15, -1, 0, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 6, 15, 0, 60, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 6, 15, 0, -1, 0.0); }));
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 6, 15, 0, 0, 60.0); }));   // no leap seconds in TDB
	CHECK(throwsInvalid([] { TDBFromGregorian(2023, 6, 15, 0, 0, -0.5); }));

	bool threw = false;
	try { TDBFromGregorian(2023, 6, 15, 23, 59, 59.999999); } catch (const std::exception& e) { threw = true; }
	CHECK(threw == false);
}

TEST(tdb_timestamp_overload_matches) {
	TimeStamp t{1969, 7, 20, 20, 17, 40.5};
	CHECK(TDBFromGregorian(t) == TDBFromGregorian(1969, 7, 20, 20, 17, 40.5));
}

// ------------------------------------------------------------ inverse: known values

TEST(greg_j2000) {
	TimeStamp t = GregorianFromTDB(0.0);
	CHECK(sameDate(t, 2000, 1, 1, 12, 0));
	CHECK(t.sec == 0.0);
}

TEST(greg_midnight_boundary) {
	TimeStamp mid = GregorianFromTDB(-43200.0);
	CHECK(sameDate(mid, 2000, 1, 1, 0, 0));
	CHECK(mid.sec == 0.0);

	TimeStamp before = GregorianFromTDB(-43201.0);   // floor, not truncation
	CHECK(sameDate(before, 1999, 12, 31, 23, 59));
	CHECK(before.sec == 59.0);
}

TEST(greg_unix_epoch) {
	TimeStamp t = GregorianFromTDB(-946728000.0);
	CHECK(sameDate(t, 1970, 1, 1, 0, 0));
	CHECK(t.sec == 0.0);
}

TEST(greg_leap_days) {
	// 2000-02-29 12:00 is day 59 of 2000
	CHECK(sameDate(GregorianFromTDB(59.0 * 86400.0), 2000, 2, 29, 12, 0));
	CHECK(sameDate(GregorianFromTDB(60.0 * 86400.0), 2000, 3, 1, 12, 0));

	// 1900 is not a leap year: Feb 28 is followed by Mar 1
	double feb28 = TDBFromGregorian(1900, 2, 28, 12, 0, 0.0);
	CHECK(sameDate(GregorianFromTDB(feb28 + 86400.0), 1900, 3, 1, 12, 0));

	// 2100 likewise
	double feb28b = TDBFromGregorian(2100, 2, 28, 12, 0, 0.0);
	CHECK(sameDate(GregorianFromTDB(feb28b + 86400.0), 2100, 3, 1, 12, 0));
}

TEST(greg_year_crossings) {
	double nye = TDBFromGregorian(1999, 12, 31, 23, 59, 59.0);
	CHECK(sameDate(GregorianFromTDB(nye + 1.0), 2000, 1, 1, 0, 0));

	double nye2 = TDBFromGregorian(1957, 12, 31, 23, 59, 59.0);
	CHECK(sameDate(GregorianFromTDB(nye2 + 1.0), 1958, 1, 1, 0, 0));

	double nye3 = TDBFromGregorian(2050, 12, 31, 23, 59, 59.0);
	CHECK(sameDate(GregorianFromTDB(nye3 + 1.0), 2051, 1, 1, 0, 0));
}

TEST(greg_just_before_midnight_no_rollover) {
	// Must stay on the same day, never 24:00 or :60
	TimeStamp a = GregorianFromTDB(43199.999);           // 2000-01-01 23:59:59.999
	CHECK(sameDate(a, 2000, 1, 1, 23, 59));
	CHECK(a.sec < 60.0);
	CHECK_NEAR(a.sec, 59.999, 1e-6);

	TimeStamp b = GregorianFromTDB(-43200.000001);      // 1999-12-31 23:59:59.999999
	CHECK(sameDate(b, 1999, 12, 31, 23, 59));
	CHECK(b.sec < 60.0);
	CHECK_NEAR(b.sec, 59.999999, 1e-6);
}

TEST(greg_fractional_seconds) {
	double t = TDBFromGregorian(1969, 7, 20, 20, 17, 40.25);
	TimeStamp s = GregorianFromTDB(t);
	CHECK(sameDate(s, 1969, 7, 20, 20, 17));
	CHECK_NEAR(s.sec, 40.25, 1e-6);
}

TEST(greg_bad_input_throws) {
	CHECK(throwsInvalid([] { GregorianFromTDB(std::numeric_limits<double>::quiet_NaN()); }));
	CHECK(throwsInvalid([] { GregorianFromTDB(std::numeric_limits<double>::infinity()); }));
	CHECK(throwsInvalid([] { GregorianFromTDB(-std::numeric_limits<double>::infinity()); }));
}

// ------------------------------------------------------------ round trips

TEST(greg_round_trip_from_dates) {
	// Every day at noon from 1900 through 2100, date -> TDB -> date exact
	bool allSame = true;
	for(int y = 1900; y <= 2100; y++) {
		for(int m = 1; m <= 12; m++) {
			for(int d = 1; d <= monthLength(m, y); d++) {
				TimeStamp t = GregorianFromTDB(TDBFromGregorian(y, m, d, 12, 0, 0.0));
				if(!sameDate(t, y, m, d, 12, 0) || t.sec != 0.0) allSame = false;
			}
		}
	}
	CHECK(allSame);
}

TEST(greg_round_trip_from_times) {
	// Random times across about 1900-2100: TDB -> date -> TDB, and every field in range
	unsigned long long state = 12345;
	double worst = 0.0;
	bool fieldsOk = true;

	for(int i = 0; i < 20000; i++) {
		double t = (lcgNext(state) * 2.0 - 1.0) * 3.15e9;
		TimeStamp s = GregorianFromTDB(t);

		if(s.month < 1 || s.month > 12) fieldsOk = false;
		if(s.day < 1 || s.day > monthLength(s.month, s.year)) fieldsOk = false;
		if(s.hr < 0 || s.hr > 23 || s.min < 0 || s.min > 59) fieldsOk = false;
		if(s.sec < 0.0 || s.sec >= 60.0) fieldsOk = false;

		double back = TDBFromGregorian(s);
		double err = std::fabs(back - t);
		if(err > worst) worst = err;
	}

	CHECK(fieldsOk);
	CHECK(worst < 1e-6);   // half a microsecond is the double resolution out here
}