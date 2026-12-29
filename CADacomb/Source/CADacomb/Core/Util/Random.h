#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace CADacomb
{
    // Cross-platform deterministic PRNG (Xoshiro256** seeded via SplitMix64) with derive() and thread-local current().
    class Random final
    {
      public:
        explicit Random(uint64_t seed);
        virtual ~Random();

        uint64_t nextUint64();
        int64_t  nextInt(int64_t minInclusive, int64_t maxInclusive);
        double   nextDouble();
        double   nextDouble(double minInclusive, double maxExclusive);
        bool     nextBool(double probability = 0.5);

        Random derive(uint64_t key) const;

        static Random& current();
        static void    pushCurrent(uint64_t seed);
        static void    popCurrent();

      private:
        static Random   createDefaultRandom();
        static uint64_t splitMix64(uint64_t& value);
        static uint64_t rotl(uint64_t value, int shift);

        static thread_local Random              defaultRandom;
        static thread_local std::vector<Random> activeScopes;

        std::array<uint64_t, 4> state;
    };
}
