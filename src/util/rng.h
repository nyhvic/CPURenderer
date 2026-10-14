#pragma once
#include<cstdint>

class PCG32 {
	// reference : pcg-random.org
	uint64_t state;
	uint64_t inc;

public:
	PCG32(uint64_t seed, uint64_t sequence = 0) {
		state = 0;
		inc = (sequence << 1) | 1;
		nextUint32();
		state += seed;
		nextUint32();
	}

	uint32_t nextUint32() {
		uint64_t old = state;
		state = old * 6364136223846793005ULL + inc;
		uint32_t xorshifted = static_cast<uint32_t>(((old >> 18) ^ old) >> 27);
		uint32_t rot = static_cast<uint32_t>(old >> 59);
		return (xorshifted >> rot) | (xorshifted << ((32 - rot) & 31));
	}

	double nextDouble() {
		return nextUint32() * 1.0 / 4294967296.0;
	}
};