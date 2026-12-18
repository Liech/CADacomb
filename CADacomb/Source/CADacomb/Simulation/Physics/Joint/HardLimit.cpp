#include "CADacomb/Simulation/Physics/Joint/HardLimit.h"

namespace CADacomb::Physics
{
    HardLimit::HardLimit() {}

    HardLimit::HardLimit(JointDofMode modeInput, double minInput, double maxInput)
      : mode(modeInput)
      , minValue(minInput)
      , maxValue(maxInput)
    {
    }

    HardLimit::~HardLimit() {}

    HardLimit HardLimit::makeFree()
    {
        return HardLimit(JointDofMode::Free, 0.0, 0.0);
    }

    HardLimit HardLimit::makeLocked()
    {
        return HardLimit(JointDofMode::Locked, 0.0, 0.0);
    }

    HardLimit HardLimit::makeLimited(double minInput, double maxInput)
    {
        return HardLimit(JointDofMode::Limited, minInput, maxInput);
    }

    JointDofMode HardLimit::getMode() const
    {
        return mode;
    }

    void HardLimit::setMode(JointDofMode newMode)
    {
        mode = newMode;
    }

    double HardLimit::getMin() const
    {
        return minValue;
    }

    void HardLimit::setMin(double newMin)
    {
        minValue = newMin;
    }

    double HardLimit::getMax() const
    {
        return maxValue;
    }

    void HardLimit::setMax(double newMax)
    {
        maxValue = newMax;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("HardLimit/FactoriesAndAccessors")
{
    CHECK(CADacomb::Physics::HardLimit::makeFree().getMode() == CADacomb::Physics::JointDofMode::Free);
    CHECK(CADacomb::Physics::HardLimit::makeLocked().getMode() == CADacomb::Physics::JointDofMode::Locked);

    CADacomb::Physics::HardLimit lim = CADacomb::Physics::HardLimit::makeLimited(-1.2, 0.8);
    CHECK(lim.getMode() == CADacomb::Physics::JointDofMode::Limited);
    CHECK(lim.getMin() == Catch::Approx(-1.2));
    CHECK(lim.getMax() == Catch::Approx(0.8));
}
#endif
