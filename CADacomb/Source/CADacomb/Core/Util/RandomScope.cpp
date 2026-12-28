#include "CADacomb/Core/Util/RandomScope.h"

#include "CADacomb/Core/Util/Random.h"

namespace CADacomb
{
    RandomScope::RandomScope(uint64_t seed)
    {
        Random::pushCurrent(seed);
    }

    RandomScope::~RandomScope()
    {
        Random::popCurrent();
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("RandomScope/DeterministicAndNestable")
{
    uint64_t runA1 = 0ULL;
    uint64_t runA2 = 0ULL;
    uint64_t inner = 0ULL;
    {
        CADacomb::RandomScope outer(12345ULL);
        runA1 = CADacomb::Random::current().nextUint64();
        {
            CADacomb::RandomScope nested(67890ULL);
            inner = CADacomb::Random::current().nextUint64();
        }
        runA2 = CADacomb::Random::current().nextUint64();
    }

    uint64_t runB1      = 0ULL;
    uint64_t runB2      = 0ULL;
    uint64_t innerCheck = 0ULL;
    {
        CADacomb::RandomScope outer(12345ULL);
        runB1 = CADacomb::Random::current().nextUint64();
        {
            CADacomb::RandomScope nested(67890ULL);
            innerCheck = CADacomb::Random::current().nextUint64();
        }
        runB2 = CADacomb::Random::current().nextUint64();
    }

    CHECK(runA1 == runB1);
    CHECK(runA2 == runB2);
    CHECK(inner == innerCheck);
    CHECK(runA1 != inner);

    const uint64_t outside1 = CADacomb::Random::current().nextUint64();
    const uint64_t outside2 = CADacomb::Random::current().nextUint64();
    CHECK(outside1 != outside2);
    CHECK(outside1 != runA1);
}
#endif
