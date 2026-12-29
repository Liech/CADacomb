#pragma once

#include <cstdint>

namespace CADacomb
{
    // RAII guard temporarily replacing Random::current() on the calling thread with a deterministic seeded generator.
    class RandomScope final
    {
      public:
        explicit RandomScope(uint64_t seed);
        virtual ~RandomScope();

        RandomScope(const RandomScope&)            = delete;
        RandomScope& operator=(const RandomScope&) = delete;
    };
}
