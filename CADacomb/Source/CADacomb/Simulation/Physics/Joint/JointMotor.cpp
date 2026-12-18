#include "CADacomb/Simulation/Physics/Joint/JointMotor.h"

namespace CADacomb::Physics
{
    JointMotor::JointMotor() {}

    JointMotor::~JointMotor() {}

    JointMotor JointMotor::makeOff()
    {
        return JointMotor();
    }

    JointMotor JointMotor::makePosition(double targetPositionInput, double stiffnessInput, double dampingInput, double maxForceInput)
    {
        JointMotor motor;
        motor.setMode(JointMotorMode::Position);
        motor.setTargetPosition(targetPositionInput);
        motor.setStiffness(stiffnessInput);
        motor.setDamping(dampingInput);
        motor.setMaxForce(maxForceInput);
        return motor;
    }

    JointMotor JointMotor::makeVelocity(double targetVelocityInput, double maxForceInput)
    {
        JointMotor motor;
        motor.setMode(JointMotorMode::Velocity);
        motor.setTargetVelocity(targetVelocityInput);
        motor.setMaxForce(maxForceInput);
        return motor;
    }

    JointMotorMode JointMotor::getMode() const
    {
        return mode;
    }

    void JointMotor::setMode(JointMotorMode newMode)
    {
        mode = newMode;
    }

    double JointMotor::getTargetPosition() const
    {
        return targetPosition;
    }

    void JointMotor::setTargetPosition(double newTargetPosition)
    {
        targetPosition = newTargetPosition;
    }

    double JointMotor::getTargetVelocity() const
    {
        return targetVelocity;
    }

    void JointMotor::setTargetVelocity(double newTargetVelocity)
    {
        targetVelocity = newTargetVelocity;
    }

    double JointMotor::getStiffness() const
    {
        return stiffness;
    }

    void JointMotor::setStiffness(double newStiffness)
    {
        stiffness = newStiffness;
    }

    double JointMotor::getDamping() const
    {
        return damping;
    }

    void JointMotor::setDamping(double newDamping)
    {
        damping = newDamping;
    }

    double JointMotor::getMaxForce() const
    {
        return maxForce;
    }

    void JointMotor::setMaxForce(double newMaxForce)
    {
        maxForce = newMaxForce;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("JointMotor/FactoriesAndAccessors")
{
    CADacomb::Physics::JointMotor posMotor = CADacomb::Physics::JointMotor::makePosition(0.5, 300.0, 25.0, 800.0);
    CHECK(posMotor.getMode() == CADacomb::Physics::JointMotorMode::Position);
    CHECK(posMotor.getTargetPosition() == Catch::Approx(0.5));
    CHECK(posMotor.getStiffness() == Catch::Approx(300.0));
    CHECK(posMotor.getDamping() == Catch::Approx(25.0));
    CHECK(posMotor.getMaxForce() == Catch::Approx(800.0));

    CADacomb::Physics::JointMotor velMotor = CADacomb::Physics::JointMotor::makeVelocity(2.0, 400.0);
    CHECK(velMotor.getMode() == CADacomb::Physics::JointMotorMode::Velocity);
    CHECK(velMotor.getTargetVelocity() == Catch::Approx(2.0));
    CHECK(velMotor.getMaxForce() == Catch::Approx(400.0));
}
#endif
