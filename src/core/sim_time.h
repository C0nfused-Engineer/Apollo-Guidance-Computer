// sim_time.h
#ifndef SIM_TIME_H
#define SIM_TIME_H

struct TimeStamp {
	int year, month, day, hr, min;
	double sec;
};

bool isLeap(int year);
int yearLength(int year);
int monthLength(int month, int year);
double TDBFromGregorian(int year, int month, int day, int hr, int min, double sec);
double TDBFromGregorian(TimeStamp t);
TimeStamp GregorianFromTDB(double TDB);

#endif