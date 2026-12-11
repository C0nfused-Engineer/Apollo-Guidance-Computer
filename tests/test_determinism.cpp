// test_determinism.cpp - bit-for-bit reproducibility of the N-body propagation
//
// The golden hash below is the FNV-1a hash of the raw bytes of every body's
// position and velocity after one Julian year (420768 steps of 75 s) from
// data/systems/j2000.sys. Verified identical under GCC 13 and Clang 18 at
// -O0, -O3 and -O3 -march=native.
//
// If this fails after an intentional change to the force model, integrator or
// j2000.sys, the result really did change: update the golden value to the
// printed hash. If it fails with no physics change, determinism is broken
// (look for -ffast-math, FMA contraction, or a libm call in the integration path).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include "test.h"
#include "core/constants.h"
#include "env/system_loader.h"
#include "env/integrators.h"

static uint64_t hashStates(const std::vector<StateVector>& states) {
	uint64_t h = 14695981039346656037ull; // FNV-1a 64-bit offset basis
	for(const StateVector& b : states) {
		const double v[6] = {
			b.position.x(), b.position.y(), b.position.z(),
			b.velocity.x(), b.velocity.y(), b.velocity.z()
		};
		unsigned char bytes[sizeof v];
		std::memcpy(bytes, v, sizeof v);
		for(unsigned char c : bytes) {
			h ^= c;
			h *= 1099511628211ull; // FNV-1a 64-bit prime
		}
	}
	return h;
}

TEST(determinism_load_hash) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	const uint64_t h = hashStates(s.getStates());
	if(h != 0xa98ebb52b788f341ull) std::printf("    load hash = %016llx\n", (unsigned long long)h);
	CHECK(h == 0xa98ebb52b788f341ull);
}

TEST(determinism_1yr_hash) {
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;

	const long long steps = std::llround(constants::julian_sec_year / s.dt);
	CHECK(steps == 420768);

	std::vector<StateVector> st = s.getStates();
	for(long long i = 0; i < steps; i++) {
		st = yoshida4(s, st, s.dt);
	}

	const uint64_t h = hashStates(st);
	if(h != 0xa4e6ce252881d397ull) std::printf("    1 yr hash = %016llx\n", (unsigned long long)h);
	CHECK(h == 0xa4e6ce252881d397ull);
}

TEST(determinism_repeat_run) {
	// Two runs in the same process must match exactly (no hidden state)
	SolarSystem s = buildFromFile("data/systems/j2000.sys");
	s.dt = 75.0;

	std::vector<StateVector> a = s.getStates();
	std::vector<StateVector> b = s.getStates();
	for(int i = 0; i < 10000; i++) a = yoshida4(s, a, s.dt);
	for(int i = 0; i < 10000; i++) b = yoshida4(s, b, s.dt);

	CHECK(hashStates(a) == hashStates(b));
}
