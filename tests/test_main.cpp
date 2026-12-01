// test_main.cpp
#include <exception>
#include "test.h"

std::vector<TestCase>& registry() {
	static std::vector<TestCase> tests;
	return tests;
}
int g_failures = 0;

int main() {
	int failed = 0;
	for(const TestCase& t : registry()) {
		g_failures = 0;
		try {
			t.fn();
		} catch(const std::exception& e) {
			g_failures++;
			std::printf("    threw: %s\n", e.what());
		}
		std::printf("%s  %s\n", g_failures ? "FAIL" : "pass", t.name);
		if(g_failures) failed++;
	}
	std::printf("\n%zu tests, %d failed\n", registry().size(), failed);
	return failed ? 1 : 0;
}