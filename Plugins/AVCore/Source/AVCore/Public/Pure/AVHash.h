// Copyright AetherVoxel. All rights reserved.
//
// AVHash.h — deterministic integer hashing for seeded generation.
//
// World generation must be a pure function of (planetSeed, position). These hashes are
// platform-independent (no std::hash, no pointer values) so the same seed produces the same
// planet on every machine, thread and build. Golden values are pinned in the test suite.

#pragma once

#include <cstdint>

namespace AV
{
	/** SplitMix64 finaliser (Steele, Lea, Flood 2014). */
	constexpr uint64_t Mix64(uint64_t X)
	{
		X += 0x9E3779B97F4A7C15ull;
		X = (X ^ (X >> 30)) * 0xBF58476D1CE4E5B9ull;
		X = (X ^ (X >> 27)) * 0x94D049BB133111EBull;
		return X ^ (X >> 31);
	}

	/** Hash a seed with an integer lattice coordinate. */
	constexpr uint64_t HashLattice(uint64_t Seed, int64_t IX, int64_t IY, int64_t IZ)
	{
		uint64_t H = Mix64(Seed);
		H = Mix64(H ^ static_cast<uint64_t>(IX));
		H = Mix64(H ^ static_cast<uint64_t>(IY));
		H = Mix64(H ^ static_cast<uint64_t>(IZ));
		return H;
	}

	/** Map a hash to [0, 1). */
	constexpr double HashToUnit(uint64_t H)
	{
		return static_cast<double>(H >> 11) * (1.0 / 9007199254740992.0); // 2^53
	}
} // namespace AV
