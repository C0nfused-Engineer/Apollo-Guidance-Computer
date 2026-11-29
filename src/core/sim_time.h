// sim_time.h
#ifndef SIM_TIME_H
#define SIM_TIME_H

#include <cstdint>
#include "core/constants.h"

struct timeStamp {
	int year, month, day, hr, min;
	double sec;
};

inline bool isLeap(int year) {
	return (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
}	

inline double TDBFromGregorian(int year, int month, int day, int hr, int min, double sec) {
	static constexpr int lengths[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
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

#endif