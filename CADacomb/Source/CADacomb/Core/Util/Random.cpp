#include "CADacomb/Core/Util/Random.h"

#include <cassert>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace CADacomb
{
    thread_local Random              Random::defaultRandom = Random::createDefaultRandom();
    thread_local std::vector<Random> Random::activeScopes;

    Random::Random(uint64_t seed)
    {
        uint64_t currentSeed = seed;
        for (size_t i = 0; i < state.size(); i++)
        {
            state[i] = splitMix64(currentSeed);
        }
    }

    Random::~Random() {}

    uint64_t Random::nextUint64()
    {
        const uint64_t result = rotl(state[1] * 5ULL, 7) * 9ULL;
        const uint64_t t      = state[1] << 17;

        state[2] ^= state[0];
        state[3] ^= state[1];
        state[1] ^= state[2];
        state[0] ^= state[3];

        state[2] ^= t;
        state[3] = rotl(state[3], 45);

        return result;
    }

    int64_t Random::nextInt(int64_t minInclusive, int64_t maxInclusive)
    {
        if (minInclusive > maxInclusive)
        {
            throw std::invalid_argument("Random::nextInt: minInclusive must be <= maxInclusive");
        }
        if (minInclusive == maxInclusive)
        {
            return minInclusive;
        }

        const uint64_t range = static_cast<uint64_t>(maxInclusive) - static_cast<uint64_t>(minInclusive);
        if (range == std::numeric_limits<uint64_t>::max())
        {
            return static_cast<int64_t>(nextUint64());
        }

        const uint64_t bound     = range + 1ULL;
        const uint64_t threshold = (0ULL - bound) % bound;

        uint64_t value = 0ULL;
        do
        {
            value = nextUint64();
        } while (value < threshold);

        return static_cast<int64_t>(static_cast<uint64_t>(minInclusive) + (value % bound));
    }

    double Random::nextDouble()
    {
        return static_cast<double>(nextUint64() >> 11) * (1.0 / 9007199254740992.0);
    }

    double Random::nextDouble(double minInclusive, double maxExclusive)
    {
        if (minInclusive > maxExclusive)
        {
            throw std::invalid_argument("Random::nextDouble: minInclusive must be <= maxExclusive");
        }
        if (minInclusive == maxExclusive)
        {
            return minInclusive;
        }
        return minInclusive + (maxExclusive - minInclusive) * nextDouble();
    }

    bool Random::nextBool(double probability)
    {
        if (probability <= 0.0)
        {
            return false;
        }
        if (probability >= 1.0)
        {
            return true;
        }
        return nextDouble() < probability;
    }

    Random Random::derive(uint64_t key) const
    {
        uint64_t mixed = (state[0] ^ state[1] ^ state[2] ^ state[3]) ^ key;
        return Random(splitMix64(mixed));
    }

    Random& Random::current()
    {
        if (!activeScopes.empty())
        {
            return activeScopes.back();
        }

        return defaultRandom;
    }

    Random Random::createDefaultRandom()
    {
        std::random_device device;
        const uint64_t     high = static_cast<uint64_t>(device());
        const uint64_t     low  = static_cast<uint64_t>(device());
        return Random((high << 32) ^ low);
    }

    void Random::pushCurrent(uint64_t seed)
    {
        activeScopes.emplace_back(seed);
    }

    void Random::popCurrent()
    {
        assert(!activeScopes.empty());
        activeScopes.pop_back();
    }

    uint64_t Random::splitMix64(uint64_t& value)
    {
        value += 0x9E3779B97F4A7C15ULL;
        uint64_t z = value;
        z          = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z          = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }

    uint64_t Random::rotl(uint64_t value, int shift)
    {
        return (value << shift) | (value >> (64 - shift));
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("Random/DeterministicAndGoldenVector")
{
    CADacomb::Random a(42ULL);
    CADacomb::Random b(42ULL);
    CADacomb::Random c(43ULL);

    const uint64_t firstA = a.nextUint64();
    const uint64_t firstB = b.nextUint64();
    const uint64_t firstC = c.nextUint64();

    CHECK(firstA == 0x15780B2E0C2EC716ULL);
    CHECK(firstA == firstB);
    CHECK(firstA != firstC);

    for (int i = 0; i < 64; i++)
    {
        CHECK(a.nextUint64() == b.nextUint64());
    }
    for (int i = 0; i < 64; i++)
    {
        CHECK(a.nextInt(-100, 100) == b.nextInt(-100, 100));
    }
    for (int i = 0; i < 64; i++)
    {
        CHECK(a.nextDouble() == b.nextDouble());
    }
}

TEST_CASE("Random/DeriveProducesIndependentDeterministicStreams")
{
    CADacomb::Random baseA(99ULL);
    CADacomb::Random baseB(99ULL);

    CADacomb::Random childA0 = baseA.derive(0ULL);
    CADacomb::Random childB0 = baseB.derive(0ULL);
    CADacomb::Random childA1 = baseA.derive(1ULL);
    CADacomb::Random childA2 = baseA.derive(2ULL);

    CHECK(baseA.nextUint64() == baseB.nextUint64());

    const uint64_t v0A = childA0.nextUint64();
    const uint64_t v0B = childB0.nextUint64();
    const uint64_t v1  = childA1.nextUint64();
    const uint64_t v2  = childA2.nextUint64();

    CHECK(v0A == v0B);
    CHECK(v0A != v1);
    CHECK(v1 != v2);
    CHECK(v0A != v2);
}

TEST_CASE("Random/BoundsAndValidation")
{
    CADacomb::Random rng(7ULL);

    CHECK(rng.nextInt(5, 5) == 5);
    CHECK(rng.nextDouble(2.5, 2.5) == 2.5);
    CHECK_FALSE(rng.nextBool(0.0));
    CHECK(rng.nextBool(1.0));

    CHECK_THROWS_AS(rng.nextInt(10, 5), std::invalid_argument);
    CHECK_THROWS_AS(rng.nextDouble(2.0, 1.0), std::invalid_argument);

    for (int i = 0; i < 200; i++)
    {
        const int64_t iv = rng.nextInt(-7, 13);
        CHECK(iv >= -7);
        CHECK(iv <= 13);

        const double dv = rng.nextDouble();
        CHECK(dv >= 0.0);
        CHECK(dv < 1.0);

        const double rv = rng.nextDouble(-3.0, 4.0);
        CHECK(rv >= -3.0);
        CHECK(rv < 4.0);
    }
}
#endif
