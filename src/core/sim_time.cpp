// sim_time.cpp
#include <cstdint>
#incldue <stdexcept>
#include "core/sim_time.h"
#include "core/constants.h"

bool isLeap(int year) {
	return (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
}	

int yearLength(int year) {
	return (isLeap(year)) ? 366 : 365s;
}

int monthLength(int month, int year) {
	static constexpr int lengths[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	int ret = lengths[month - 1];
	
	if(month == 2 && isLeap(year)) ret += 1;

	return ret;
}

double TDBFromGregorian(int year, int month, int day, int hr, int min, double sec) {
	if(month > 12 || month < 1) throw std::invalid_argument("no such month");
	static constexpr int lengths[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	if(day < 1) throw std::invalid_argument("no such day");
	if(day > lengths[month - 1] && (!(month == 2) || !(isLeap(year)) || !(day == 29))) {
		throw std::invalid_argument("month length mismatch");
	}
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
	if(!std::isfinite(TDB)) throw std::invalid_argument("need finite time");
	TDB += 43200;
	
	int64_t days = std::floor(TDB / 86400.0);
	double secOfDay = TDB - (days * 86400.0);
	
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
	
	int day = days + 1;
	int whole = std::floor(secOfDay);
	double frac = secOfDay - whole;
	int hr = whole / 3600;
	int min = (whole % 3600) / 60;
	double sec = (whole % 60) + frac;
	
	return TimeStamp{year, month, day, hr, min, sec};
}