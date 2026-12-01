// test.h
#ifndef TEST_H
#define TEST_H
#include <cmath>
#include <cstdio>
#include <vector>

struct TestCase { const char* name; void (*fn)(); };

std::vector<TestCase>& registry();
extern int g_failures;

struct Registrar {
	Registrar(const char* name, void (*fn)()) { registry().push_back({name, fn}); }
};

// TEST(name) { ... }  defines a test and registers it automatically
#define TEST(name) \
	static void name(); \
	static Registrar name##_registrar(#name, name); \
	static void name()

// CHECK(cond): record a failure but keep running the test
#define CHECK(cond) \
	do { if(!(cond)) { g_failures++; \
		std::printf("    %s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #cond); } } while(0)

// CHECK_NEAR(a, b, tol): |a - b| <= tol
#define CHECK_NEAR(a, b, tol) \
	do { double a_ = (a), b_ = (b); if(!(std::fabs(a_ - b_) <= (tol))) { g_failures++; \
		std::printf("    %s:%d: %s = %.17g, expected %.17g (tol %g)\n", \
			__FILE__, __LINE__, #a, a_, b_, (double)(tol)); } } while(0)

#endif