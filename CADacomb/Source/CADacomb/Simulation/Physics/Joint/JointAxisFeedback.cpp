#include "CADacomb/Simulation/Physics/Joint/JointAxisFeedback.h"

namespace CADacomb::Physics
{
    JointAxisFeedback::JointAxisFeedback() {}

    JointAxisFeedback::~JointAxisFeedback() {}

    double JointAxisFeedback::getPosition() const
    {
        return position;
    }

    void JointAxisFeedback::setPosition(double newPosition)
    {
        position = newPosition;
    }

    double JointAxisFeedback::getVelocity() const
    {
        return velocity;
    }

    void JointAxisFeedback::setVelocity(double newVelocity)
    {
        velocity = newVelocity;
    }

    double JointAxisFeedback::getMotorForce() const
    {
        return motorForce;
    }

    void JointAxisFeedback::setMotorForce(double newMotorForce)
    {
        motorForce = newMotorForce;
    }

    double JointAxisFeedback::getLimitForce() const
    {
        return limitForce;
    }

    void JointAxisFeedback::setLimitForce(double newLimitForce)
    {
        limitForce = newLimitForce;
    }

    double JointAxisFeedback::getSoftLimitForce() const
    {
        return softLimitForce;
    }

    void JointAxisFeedback::setSoftLimitForce(double newSoftLimitForce)
    {
        softLimitForce = newSoftLimitForce;
    }

    double JointAxisFeedback::getStrain() const
    {
        return strain;
    }

    void JointAxisFeedback::setStrain(double newStrain)
    {
        strain = newStrain;
    }

    bool JointAxisFeedback::isBroken() const
    {
        return broken;
    }

    void JointAxisFeedback::setBroken(bool newBroken)
    {
        broken = newBroken;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("JointAxisFeedback/DefaultsAndAccessors")
{
    CADacomb::Physics::JointAxisFeedback fb;
    fb.setPosition(0.4);
    fb.setVelocity(-1.2);
    fb.setMotorForce(42.5);
    fb.setLimitForce(10.0);
    fb.setSoftLimitForce(-5.0);
    fb.setStrain(0.3);
    fb.setBroken(true);

    CHECK(fb.getPosition() == Catch::Approx(0.4));
    CHECK(fb.getVelocity() == Catch::Approx(-1.2));
    CHECK(fb.getMotorForce() == Catch::Approx(42.5));
    CHECK(fb.getLimitForce() == Catch::Approx(10.0));
    CHECK(fb.getSoftLimitForce() == Catch::Approx(-5.0));
    CHECK(fb.getStrain() == Catch::Approx(0.3));
    CHECK(fb.isBroken());
}
#endif
