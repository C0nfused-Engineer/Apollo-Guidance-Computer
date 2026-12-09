// sim_time.cpp
#include <cstdint>
#include <stdexcept>
#include <cmath>
#include "core/sim_time.h"
#include "core/constants.h"

bool isLeap(int year) {
	return (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
}	

int yearLength(int year) {
	return (isLeap(year)) ? 366 : 365;
}

int monthLength(int month, int year) {
	if(month < 1 || month > 12) throw std::invalid_argument("month out of range");
	static constexpr int lengths[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	int ret = lengths[month - 1];
	
	if(month == 2 && isLeap(year)) ret += 1;

	return ret;
}

double TDBFromGregorian(int year, int month, int day, int hr, int min, double sec) {
	if(month > 12 || month < 1) throw std::invalid_argument("no such month");
	if(day < 1) throw std::invalid_argument("no such day");
	if(day > monthLength(month, year)) { throw std::invalid_argument("month length mismatch"); }
	if(hr < 0 || hr > 23) throw std::invalid_argument("no such hour");
	if(min < 0 || min > 59) throw std::invalid_argument("no such minute");
	if(sec < 0 || sec >= 60) throw std::invalid_argument("no such second");
	int64_t days = 0;
	
	if(year >= 2000) {
		for(int i = 2000; i < year; i++) {
			if(isLeap(i)) {
				days += 366;
			} else {
				days += 365;
			}
		}
		
	} else {
		for(int i = year; i <= 1999; i++) {
			if(isLeap(i)) {
				days -= 366;
			} else {
				days -= 365;
			}
		}
	}
	
	for(int i = 1; i < month; i++) {
		days += monthLength(i, year);
	}
	
	days += day - 1;
	
	return static_cast<double>(days) * constants::sec_day + sec + hr * 3600 + min * 60 -  43200;
}

double TDBFromGregorian(TimeStamp t) {
	return TDBFromGregorian(t.year, t.month, t.day, t.hr, t.min, t.sec);
}

TimeStamp GregorianFromTDB(double TDB) {
	if(!std::isfinite(TDB)) throw std::invalid_argument("need finite time");
	TDB += 43200;
	
	int64_t days = static_cast<int64_t>(std::floor(TDB / 86400.0));
	double secOfDay = TDB - (static_cast<double>(days) * 86400.0);
	
	if(secOfDay >= 86400.0) {
		days += 1;
		secOfDay -= 86400.0;
	}
	
	if(secOfDay < 0) {
		days -= 1;
		secOfDay += 86400.0;
	}
	
	int year = 2000;
	if(days >= 0) {
		while(days >= yearLength(year)) {
			days -= yearLength(year);
			year += 1;
		}
	} else {
		while(days < 0) {
			year -= 1;
			days += yearLength(year);
		}
	}
	
	int month = 1;
	while(days >= monthLength(month, year)) {
		days -= monthLength(month, year);
		month += 1;
	}
	
	int day = static_cast<int>(days) + 1;
	int whole = static_cast<int>(std::floor(secOfDay));
	double frac = secOfDay - whole;
	int hr = whole / 3600;
	int min = (whole % 3600) / 60;
	double sec = (whole % 60) + frac;
	
	return TimeStamp{year, month, day, hr, min, sec};
}