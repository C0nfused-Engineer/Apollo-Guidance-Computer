// sim_time.h
#ifndef SIM_TIME_H
#define SIM_TIME_H

struct timeStamp {
	int year, month, day, hr, min;
	double sec;
};

bool isLeap(int year);
double TDBFromGregorian(int year, int month, int day, int hr, int min, double sec);
timeStamp GregorianFromTDB(double TDB); // Stub

#endif