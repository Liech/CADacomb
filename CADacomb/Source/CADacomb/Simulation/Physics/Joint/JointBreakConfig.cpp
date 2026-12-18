#include "CADacomb/Simulation/Physics/Joint/JointBreakConfig.h"

namespace CADacomb::Physics
{
    JointBreakConfig::JointBreakConfig() {}

    JointBreakConfig::JointBreakConfig(double maxForceInput, double maxTorqueInput)
      : enabled(true)
      , maxForce(maxForceInput)
      , maxTorque(maxTorqueInput)
    {
    }

    JointBreakConfig::~JointBreakConfig() {}

    bool JointBreakConfig::isEnabled() const
    {
        return enabled;
    }

    void JointBreakConfig::setEnabled(bool newEnabled)
    {
        enabled = newEnabled;
    }

    double JointBreakConfig::getMaxForce() const
    {
        return maxForce;
    }

    void JointBreakConfig::setMaxForce(double newMaxForce)
    {
        maxForce = newMaxForce;
    }

    double JointBreakConfig::getMaxTorque() const
    {
        return maxTorque;
    }

    void JointBreakConfig::setMaxTorque(double newMaxTorque)
    {
        maxTorque = newMaxTorque;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("JointBreakConfig/DefaultsAndThresholds")
{
    CADacomb::Physics::JointBreakConfig defaultCfg;
    CHECK_FALSE(defaultCfg.isEnabled());

    CADacomb::Physics::JointBreakConfig breakCfg(500.0, 120.0);
    CHECK(breakCfg.isEnabled());
    CHECK(breakCfg.getMaxForce() == Catch::Approx(500.0));
    CHECK(breakCfg.getMaxTorque() == Catch::Approx(120.0));
}
#endif
