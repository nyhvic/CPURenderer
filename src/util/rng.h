#pragma once
#include<cstdint>

class PCG32 {
	// reference : pcg-random.org
	uint64_t mState;
	uint64_t mInc;

public:
	PCG32(uint64_t seed, uint64_t sequence = 0) {
		mState = 0;
		mInc = (sequence << 1) | 1;
		nextUint32();
		mState += seed;
		nextUint32();
	}

	uint32_t nextUint32() {
		uint64_t old = mState;
		mState = old * 6364136223846793005ULL + mInc;
		uint32_t xorshifted = static_cast<uint32_t>(((old >> 18) ^ old) >> 27);
		uint32_t rot = static_cast<uint32_t>(old >> 59);
		return (xorshifted >> rot) | (xorshifted << ((32 - rot) & 31));
	}

	double nextDouble() {
		return nextUint32() * 1.0 / 4294967296.0;
	}
};