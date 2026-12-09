// sim_time.cpp
#include <cstdint>
#include "core/sim_time.h"
#include "core/constants.h"

namespace {
	bool isLeap(int year) {
		return (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
	}	
}

double TDBFromGregorian(int year, int month, int day, int hr, int min, double sec) {
	
	if(month > 12 || month < 1) throw std::invalid_argument("no such month");
	static constexpr int lengths[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	if(day < 1) throw std::invalid_argument("no such day");
	if(day > lengths[month] && (!(month == 2) || !(isLeap(year)) || !(day == 29))) {
		throw std::invalid_argument("month length mismatch");
	}
	if(hour < 0 || hour > 23) throw std::invalid_argument("no such hour");
	if(minute < 0 || minute > 59) throw std::invalid_argument("no such minute");
	if(second < 0 || second > 60) throw std::invalid_argument("no such second");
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
		days += lengths[i - 1];
		
		if(i == 2 && isLeap(year)) {
			days += 1;
		}
	}
	
	days += day - 1;
	
	return static_cast<double>(days) * constants::sec_day + sec + hr * 3600 + min * 60 -  43200;
}

double TDBFromGregorian(TimeStamp t) {
	return TDBFromGregorian(t.year, t.month, t.day, t.hr, t.min, t.sec);
}

TimeStamp GregorianFromTDB(double TDB) {
	
}