#include "CADacomb/Simulation/Physics/Joint/SoftLimit.h"

#include <algorithm>
#include <cmath>

namespace CADacomb::Physics
{
    SoftLimit::SoftLimit() {}

    SoftLimit::SoftLimit(double minInput, double maxInput, double stiffnessInput, double dampingInput)
      : enabled(true)
      , minValue(minInput)
      , maxValue(maxInput)
      , stiffness(stiffnessInput)
      , damping(dampingInput)
    {
    }

    SoftLimit::~SoftLimit() {}

    double SoftLimit::computeForce(double value, double velocity) const
    {
        if (!enabled || (stiffness <= 0.0 && damping <= 0.0))
        {
            return 0.0;
        }

        if (value > maxValue)
        {
            double excess = value - maxValue;
            return -stiffness * excess - damping * velocity;
        }

        if (value < minValue)
        {
            double excess = value - minValue;
            return -stiffness * excess - damping * velocity;
        }

        return 0.0;
    }

    double SoftLimit::computeStrain(double value, const HardLimit& hardLimit) const
    {
        if (!enabled)
        {
            return 0.0;
        }

        if (value > maxValue)
        {
            double excess = value - maxValue;
            if (hardLimit.getMode() == JointDofMode::Limited)
            {
                double span = hardLimit.getMax() - maxValue;
                return span > 1e-9 ? std::clamp(excess / span, 0.0, 1.0) : 1.0;
            }
            return std::clamp(excess, 0.0, 1.0);
        }

        if (value < minValue)
        {
            double excess = minValue - value;
            if (hardLimit.getMode() == JointDofMode::Limited)
            {
                double span = minValue - hardLimit.getMin();
                return span > 1e-9 ? std::clamp(excess / span, 0.0, 1.0) : 1.0;
            }
            return std::clamp(excess, 0.0, 1.0);
        }

        return 0.0;
    }

    bool SoftLimit::isEnabled() const
    {
        return enabled;
    }

    void SoftLimit::setEnabled(bool newEnabled)
    {
        enabled = newEnabled;
    }

    double SoftLimit::getMin() const
    {
        return minValue;
    }

    void SoftLimit::setMin(double newMin)
    {
        minValue = newMin;
    }

    double SoftLimit::getMax() const
    {
        return maxValue;
    }

    void SoftLimit::setMax(double newMax)
    {
        maxValue = newMax;
    }

    double SoftLimit::getStiffness() const
    {
        return stiffness;
    }

    void SoftLimit::setStiffness(double newStiffness)
    {
        stiffness = newStiffness;
    }

    double SoftLimit::getDamping() const
    {
        return damping;
    }

    void SoftLimit::setDamping(double newDamping)
    {
        damping = newDamping;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("SoftLimit/ForceAndStrainCalculation")
{
    CADacomb::Physics::HardLimit hard = CADacomb::Physics::HardLimit::makeLimited(-1.0, 1.0);
    CADacomb::Physics::SoftLimit soft(-0.5, 0.5, 20.0, 2.0);

    CHECK(soft.computeStrain(0.25, hard) == Catch::Approx(0.0));
    CHECK(soft.computeStrain(0.75, hard) == Catch::Approx(0.5));
    CHECK(soft.computeStrain(1.0, hard) == Catch::Approx(1.0));
    CHECK(soft.computeStrain(-0.75, hard) == Catch::Approx(0.5));

    CHECK(soft.computeForce(0.25, 1.0) == Catch::Approx(0.0));
    CHECK(soft.computeForce(0.75, 0.5) == Catch::Approx(-20.0 * 0.25 - 2.0 * 0.5));
    CHECK(soft.computeForce(-0.75, -0.5) == Catch::Approx(20.0 * 0.25 + 2.0 * 0.5));
}
#endif
