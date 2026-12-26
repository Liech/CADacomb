#include "CADacomb/Simulation/Physics/Jolt/JointJ.h"

#include "CADacomb/Simulation/Physics/Jolt/RigidBodyJ.h"
#include "CADacomb/Geometry/Triangle/Triangulation.h"
#include "CADacomb/Simulation/Physics/Joint/HardLimit.h"
#include "CADacomb/Simulation/Physics/Joint/JointAxisFeedback.h"
#include "CADacomb/Simulation/Physics/Joint/JointBreakConfig.h"
#include "CADacomb/Simulation/Physics/Joint/JointMotor.h"
#include "CADacomb/Simulation/Physics/Joint/SoftLimit.h"

#include <algorithm>
#include <cfloat>
#include <cmath>

namespace CADacomb::Physics
{
    JointJ::JointJ(std::shared_ptr<JPH::PhysicsSystem> physicsSystemInput, JPH::Body& body1, JPH::Body& body2, const glm::dmat4& jointWorldTransform, JointPreset preset)
      : physicsSystem(physicsSystemInput)
      , frictions{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }
    {
        glm::dvec3 position;
        glm::dquat rotation;
        glm::dmat4 localScale;
        RigidBodyJ::decomposeTransformation(jointWorldTransform, position, rotation, localScale);

        glm::dmat3 rotMat = glm::mat3_cast(rotation);
        glm::dvec3 xAxis  = glm::normalize(rotMat[0]);
        glm::dvec3 yAxis  = glm::normalize(rotMat[1]);

        JPH::SixDOFConstraintSettings cs;
        cs.mSpace     = JPH::EConstraintSpace::WorldSpace;
        cs.mPosition1 = JPH::RVec3(static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(position.z));
        cs.mAxisX1    = JPH::Vec3(static_cast<float>(xAxis.x), static_cast<float>(xAxis.y), static_cast<float>(xAxis.z));
        cs.mAxisY1    = JPH::Vec3(static_cast<float>(yAxis.x), static_cast<float>(yAxis.y), static_cast<float>(yAxis.z));
        cs.mPosition2 = cs.mPosition1;
        cs.mAxisX2    = cs.mAxisX1;
        cs.mAxisY2    = cs.mAxisY1;
        cs.mSwingType = toJoltSwingType(swingType);

        constraint = static_cast<JPH::SixDOFConstraint*>(cs.Create(body1, body2));
        physicsSystemInput->AddConstraint(constraint);
        applyPreset(preset);
    }

    JointJ::~JointJ()
    {
        auto system = physicsSystem.lock();
        if (system && constraint != nullptr)
        {
            system->RemoveConstraint(constraint);
        }
    }

    bool JointJ::isEnabled() const
    {
        return enabled && !broken && constraint != nullptr && constraint->GetEnabled();
    }

    void JointJ::setEnabled(bool newEnabled)
    {
        enabled = newEnabled;
        if (constraint != nullptr)
        {
            constraint->SetEnabled(enabled && !broken);
        }
    }

    JointSwingType JointJ::getSwingType() const
    {
        return swingType;
    }

    void JointJ::setSwingType(JointSwingType newSwingType)
    {
        if (swingType == newSwingType)
        {
            return;
        }
        swingType   = newSwingType;
        auto system = physicsSystem.lock();
        if (!system || constraint == nullptr)
        {
            return;
        }

        JPH::Body*                        body1 = constraint->GetBody1();
        JPH::Body*                        body2 = constraint->GetBody2();
        JPH::Ref<JPH::ConstraintSettings> raw   = constraint->GetConstraintSettings();
        JPH::SixDOFConstraintSettings*    cs    = static_cast<JPH::SixDOFConstraintSettings*>(raw.GetPtr());
        cs->mSwingType                          = toJoltSwingType(swingType);

        system->RemoveConstraint(constraint);
        constraint = static_cast<JPH::SixDOFConstraint*>(cs->Create(*body1, *body2));
        system->AddConstraint(constraint);
        syncAllToConstraint();
    }

    void JointJ::applyPreset(JointPreset preset)
    {
        for (size_t i = 0; i < 6; i++)
        {
            hardLimits[i] = HardLimit::makeLocked();
            softLimits[i] = SoftLimit();
            motors[i]     = JointMotor::makeOff();
            frictions[i]  = 0.0;
        }

        if (preset == JointPreset::Hinge)
        {
            hardLimits[jointAxisIndex(JointAxis::AngularZ)] = HardLimit::makeFree();
        }
        else if (preset == JointPreset::Slider)
        {
            hardLimits[jointAxisIndex(JointAxis::LinearX)] = HardLimit::makeFree();
        }
        else if (preset == JointPreset::BallSocket)
        {
            hardLimits[jointAxisIndex(JointAxis::AngularX)] = HardLimit::makeFree();
            hardLimits[jointAxisIndex(JointAxis::AngularY)] = HardLimit::makeFree();
            hardLimits[jointAxisIndex(JointAxis::AngularZ)] = HardLimit::makeFree();
        }
        else if (preset == JointPreset::SwingTwistCone)
        {
            hardLimits[jointAxisIndex(JointAxis::AngularX)] = HardLimit::makeFree();
            hardLimits[jointAxisIndex(JointAxis::AngularY)] = HardLimit::makeLimited(-0.75, 0.75);
            hardLimits[jointAxisIndex(JointAxis::AngularZ)] = HardLimit::makeLimited(-0.75, 0.75);
            setSwingType(JointSwingType::Cone);
        }
        else if (preset == JointPreset::Free)
        {
            for (size_t i = 0; i < 6; i++)
            {
                hardLimits[i] = HardLimit::makeFree();
            }
        }

        syncAllToConstraint();
    }

    HardLimit JointJ::getHardLimit(JointAxis axis) const
    {
        return hardLimits[jointAxisIndex(axis)];
    }

    void JointJ::setHardLimit(JointAxis axis, const HardLimit& hardLimit)
    {
        hardLimits[jointAxisIndex(axis)] = hardLimit;
        syncLimitsToConstraint();
        syncMotorsToConstraint();
    }

    SoftLimit JointJ::getSoftLimit(JointAxis axis) const
    {
        return softLimits[jointAxisIndex(axis)];
    }

    void JointJ::setSoftLimit(JointAxis axis, const SoftLimit& softLimit)
    {
        softLimits[jointAxisIndex(axis)] = softLimit;
    }

    JointMotor JointJ::getMotor(JointAxis axis) const
    {
        return motors[jointAxisIndex(axis)];
    }

    void JointJ::setMotor(JointAxis axis, const JointMotor& motor)
    {
        motors[jointAxisIndex(axis)] = motor;
        syncMotorsToConstraint();
    }

    double JointJ::getFriction(JointAxis axis) const
    {
        return frictions[jointAxisIndex(axis)];
    }

    void JointJ::setFriction(JointAxis axis, double maxFriction)
    {
        frictions[jointAxisIndex(axis)] = std::max(0.0, maxFriction);
        syncFrictionToConstraint();
    }

    JointBreakConfig JointJ::getBreakConfig() const
    {
        return breakConfig;
    }

    void JointJ::setBreakConfig(const JointBreakConfig& config)
    {
        breakConfig = config;
    }

    bool JointJ::isBroken() const
    {
        return broken;
    }

    void JointJ::resetBroken()
    {
        broken = false;
        for (size_t i = 0; i < 6; i++)
        {
            feedback[i].setBroken(false);
        }
        if (constraint != nullptr)
        {
            constraint->SetEnabled(enabled);
        }
    }

    JointAxisFeedback JointJ::getAxisFeedback(JointAxis axis) const
    {
        return feedback[jointAxisIndex(axis)];
    }

    double JointJ::getReactionForce() const
    {
        return reactionForce;
    }

    double JointJ::getReactionTorque() const
    {
        return reactionTorque;
    }

    void JointJ::preStepSoftLimits()
    {
        if (constraint == nullptr || !isEnabled())
        {
            for (size_t i = 0; i < 6; i++)
            {
                feedback[i].setSoftLimitForce(0.0);
                feedback[i].setStrain(0.0);
                feedback[i].setBroken(broken);
            }
            return;
        }

        std::array<double, 6>    positions;
        std::array<double, 6>    velocities;
        std::array<JPH::Vec3, 3> worldAxes;
        sampleAxisKinematics(positions, velocities, worldAxes);

        JPH::Body* body1 = constraint->GetBody1();
        JPH::Body* body2 = constraint->GetBody2();

        for (size_t i = 0; i < 6; i++)
        {
            double force  = softLimits[i].computeForce(positions[i], velocities[i]);
            double strain = softLimits[i].computeStrain(positions[i], hardLimits[i]);
            feedback[i].setSoftLimitForce(force);
            feedback[i].setStrain(strain);
            if (i < 3)
            {
                applyAxisForce(body1, body2, worldAxes[i], force);
            }
            else
            {
                applyAxisTorque(body1, body2, worldAxes[i - 3], force);
            }
        }
    }

    void JointJ::postStepFeedbackAndBreaking(double deltaTime)
    {
        if (constraint == nullptr)
        {
            return;
        }

        std::array<double, 6>    positions;
        std::array<double, 6>    velocities;
        std::array<JPH::Vec3, 3> worldAxes;
        sampleAxisKinematics(positions, velocities, worldAxes);

        double    invDt       = (deltaTime > 1e-9 && isEnabled()) ? (1.0 / deltaTime) : 0.0;
        JPH::Vec3 linMotor    = constraint->GetTotalLambdaMotorTranslation();
        JPH::Vec3 angMotor    = constraint->GetTotalLambdaMotorRotation();
        JPH::Vec3 linReaction = constraint->GetTotalLambdaPosition();
        JPH::Vec3 angReaction = constraint->GetTotalLambdaRotation();

        double motorVals[6]    = { linMotor.GetX() * invDt, linMotor.GetY() * invDt, linMotor.GetZ() * invDt, angMotor.GetX() * invDt, angMotor.GetY() * invDt, angMotor.GetZ() * invDt };
        double reactionVals[6] = { linReaction.GetX() * invDt, linReaction.GetY() * invDt, linReaction.GetZ() * invDt,
                                   angReaction.GetX() * invDt, angReaction.GetY() * invDt, angReaction.GetZ() * invDt };

        reactionForce  = static_cast<double>(linReaction.Length()) * invDt;
        reactionTorque = static_cast<double>(angReaction.Length()) * invDt;

        if (isEnabled() && breakConfig.isEnabled())
        {
            bool forceExceeded  = breakConfig.getMaxForce() > 0.0 && reactionForce > breakConfig.getMaxForce();
            bool torqueExceeded = breakConfig.getMaxTorque() > 0.0 && reactionTorque > breakConfig.getMaxTorque();
            if (forceExceeded || torqueExceeded)
            {
                broken = true;
                constraint->SetEnabled(false);
            }
        }

        for (size_t i = 0; i < 6; i++)
        {
            feedback[i].setPosition(positions[i]);
            feedback[i].setVelocity(velocities[i]);
            feedback[i].setMotorForce(motorVals[i]);
            feedback[i].setLimitForce(reactionVals[i]);
            feedback[i].setBroken(broken);
        }
    }

    void JointJ::syncAllToConstraint()
    {
        if (constraint == nullptr)
        {
            return;
        }
        constraint->SetEnabled(enabled && !broken);
        syncLimitsToConstraint();
        syncFrictionToConstraint();
        syncMotorsToConstraint();
    }

    void JointJ::syncLimitsToConstraint()
    {
        if (constraint == nullptr)
        {
            return;
        }

        float linMin[3];
        float linMax[3];
        for (size_t i = 0; i < 3; i++)
        {
            if (hardLimits[i].getMode() == JointDofMode::Locked)
            {
                linMin[i] = FLT_MAX;
                linMax[i] = -FLT_MAX;
            }
            else if (hardLimits[i].getMode() == JointDofMode::Limited)
            {
                linMin[i] = static_cast<float>(hardLimits[i].getMin());
                linMax[i] = static_cast<float>(hardLimits[i].getMax());
            }
            else
            {
                linMin[i] = -FLT_MAX;
                linMax[i] = FLT_MAX;
            }
        }
        constraint->SetTranslationLimits(JPH::Vec3(linMin[0], linMin[1], linMin[2]), JPH::Vec3(linMax[0], linMax[1], linMax[2]));

        float angMin[3];
        float angMax[3];
        for (size_t i = 0; i < 3; i++)
        {
            const HardLimit& lim = hardLimits[3 + i];
            if (lim.getMode() == JointDofMode::Locked)
            {
                angMin[i] = FLT_MAX;
                angMax[i] = -FLT_MAX;
            }
            else if (lim.getMode() == JointDofMode::Limited)
            {
                if (swingType == JointSwingType::Cone && i > 0)
                {
                    float halfCone = std::clamp(static_cast<float>(std::max(std::abs(lim.getMin()), std::abs(lim.getMax()))), 0.0f, JPH::JPH_PI);
                    angMin[i]      = -halfCone;
                    angMax[i]      = halfCone;
                }
                else
                {
                    angMin[i] = std::clamp(static_cast<float>(lim.getMin()), -JPH::JPH_PI, JPH::JPH_PI);
                    angMax[i] = std::clamp(static_cast<float>(lim.getMax()), angMin[i], JPH::JPH_PI);
                }
            }
            else
            {
                angMin[i] = -FLT_MAX;
                angMax[i] = FLT_MAX;
            }
        }
        constraint->SetRotationLimits(JPH::Vec3(angMin[0], angMin[1], angMin[2]), JPH::Vec3(angMax[0], angMax[1], angMax[2]));
    }

    void JointJ::syncMotorsToConstraint()
    {
        if (constraint == nullptr)
        {
            return;
        }

        for (size_t i = 0; i < 6; i++)
        {
            JPH::SixDOFConstraintSettings::EAxis jAxis = static_cast<JPH::SixDOFConstraintSettings::EAxis>(i);
            constraint->GetMotorSettings(jAxis)        = toJoltMotorSettings(motors[i]);
            if (constraint->IsFixedAxis(jAxis))
            {
                constraint->SetMotorState(jAxis, JPH::EMotorState::Off);
            }
            else
            {
                constraint->SetMotorState(jAxis, toJoltMotorState(motors[i].getMode()));
            }
        }

        constraint->SetTargetPositionCS(
          JPH::Vec3(static_cast<float>(motors[0].getTargetPosition()), static_cast<float>(motors[1].getTargetPosition()), static_cast<float>(motors[2].getTargetPosition())));
        constraint->SetTargetVelocityCS(
          JPH::Vec3(static_cast<float>(motors[0].getTargetVelocity()), static_cast<float>(motors[1].getTargetVelocity()), static_cast<float>(motors[2].getTargetVelocity())));
        constraint->SetTargetOrientationCS(
          JPH::Quat::sEulerAngles(JPH::Vec3(static_cast<float>(motors[3].getTargetPosition()), static_cast<float>(motors[4].getTargetPosition()), static_cast<float>(motors[5].getTargetPosition()))));
        constraint->SetTargetAngularVelocityCS(
          JPH::Vec3(static_cast<float>(motors[3].getTargetVelocity()), static_cast<float>(motors[4].getTargetVelocity()), static_cast<float>(motors[5].getTargetVelocity())));
    }

    void JointJ::syncFrictionToConstraint()
    {
        if (constraint == nullptr)
        {
            return;
        }
        for (size_t i = 0; i < 6; i++)
        {
            JPH::SixDOFConstraintSettings::EAxis jAxis = static_cast<JPH::SixDOFConstraintSettings::EAxis>(i);
            constraint->SetMaxFriction(jAxis, static_cast<float>(frictions[i]));
        }
    }

    void JointJ::sampleAxisKinematics(std::array<double, 6>& outPositions, std::array<double, 6>& outVelocities, std::array<JPH::Vec3, 3>& outWorldAxes) const
    {
        JPH::Body* body1 = constraint->GetBody1();
        JPH::Body* body2 = constraint->GetBody2();
        JPH::Mat44 c1    = constraint->GetConstraintToBody1Matrix();
        JPH::Mat44 c2    = constraint->GetConstraintToBody2Matrix();

        outWorldAxes[0] = (body1->GetRotation() * c1.GetAxisX()).Normalized();
        outWorldAxes[1] = (body1->GetRotation() * c1.GetAxisY()).Normalized();
        outWorldAxes[2] = (body1->GetRotation() * c1.GetAxisZ()).Normalized();

        JPH::RVec3 p1    = body1->GetCenterOfMassTransform() * c1.GetTranslation();
        JPH::RVec3 p2    = body2->GetCenterOfMassTransform() * c2.GetTranslation();
        JPH::Vec3  delta = JPH::Vec3(p2 - p1);
        JPH::Vec3  relV  = body2->GetLinearVelocity() - body1->GetLinearVelocity();
        JPH::Vec3  relW  = body2->GetAngularVelocity() - body1->GetAngularVelocity();

        for (size_t i = 0; i < 3; i++)
        {
            outPositions[i]      = static_cast<double>(delta.Dot(outWorldAxes[i]));
            outVelocities[i]     = static_cast<double>(relV.Dot(outWorldAxes[i]));
            outVelocities[3 + i] = static_cast<double>(relW.Dot(outWorldAxes[i]));
        }

        decomposeSwingTwistX(constraint->GetRotationInConstraintSpace(), outPositions[3], outPositions[4], outPositions[5]);
    }

    void JointJ::applyAxisForce(JPH::Body* body1, JPH::Body* body2, JPH::Vec3Arg worldAxis, double force) const
    {
        if (std::abs(force) <= 1e-9)
        {
            return;
        }
        JPH::Vec3 fVec = worldAxis * static_cast<float>(force);
        if (body2->IsDynamic())
        {
            body2->AddForce(fVec);
        }
        if (body1->IsDynamic())
        {
            body1->AddForce(-fVec);
        }
    }

    void JointJ::applyAxisTorque(JPH::Body* body1, JPH::Body* body2, JPH::Vec3Arg worldAxis, double torque) const
    {
        if (std::abs(torque) <= 1e-9)
        {
            return;
        }
        JPH::Vec3 tVec = worldAxis * static_cast<float>(torque);
        if (body2->IsDynamic())
        {
            body2->AddTorque(tVec);
        }
        if (body1->IsDynamic())
        {
            body1->AddTorque(-tVec);
        }
    }

    JPH::MotorSettings JointJ::toJoltMotorSettings(const JointMotor& motor)
    {
        JPH::MotorSettings ms;
        ms.mSpringSettings.mMode      = JPH::ESpringMode::StiffnessAndDamping;
        ms.mSpringSettings.mStiffness = static_cast<float>(std::max(0.0, motor.getStiffness()));
        ms.mSpringSettings.mDamping   = static_cast<float>(std::max(0.0, motor.getDamping()));
        float maxForce                = static_cast<float>(std::max(0.0, motor.getMaxForce()));
        ms.SetForceLimit(maxForce);
        ms.SetTorqueLimit(maxForce);
        return ms;
    }

    JPH::EMotorState JointJ::toJoltMotorState(JointMotorMode mode)
    {
        switch (mode)
        {
            case JointMotorMode::Off:
                return JPH::EMotorState::Off;
            case JointMotorMode::Velocity:
                return JPH::EMotorState::Velocity;
            case JointMotorMode::Position:
                return JPH::EMotorState::Position;
        }
        return JPH::EMotorState::Off;
    }

    JPH::ESwingType JointJ::toJoltSwingType(JointSwingType type)
    {
        return type == JointSwingType::Cone ? JPH::ESwingType::Cone : JPH::ESwingType::Pyramid;
    }

    void JointJ::decomposeSwingTwistX(JPH::QuatArg q, double& outTwistX, double& outSwingY, double& outSwingZ)
    {
        double qx = static_cast<double>(q.GetX());
        double qy = static_cast<double>(q.GetY());
        double qz = static_cast<double>(q.GetZ());
        double qw = static_cast<double>(q.GetW());
        if (qw < 0.0)
        {
            qx = -qx;
            qy = -qy;
            qz = -qz;
            qw = -qw;
        }

        double twistNorm = std::hypot(qx, qw);
        double tx        = twistNorm > 1e-12 ? (qx / twistNorm) : 0.0;
        double tw        = twistNorm > 1e-12 ? (qw / twistNorm) : 1.0;
        outTwistX        = 2.0 * std::atan2(tx, tw);

        JPH::Quat twistQuat(static_cast<float>(tx), 0.0f, 0.0f, static_cast<float>(tw));
        JPH::Quat swingQuat = JPH::Quat(static_cast<float>(qx), static_cast<float>(qy), static_cast<float>(qz), static_cast<float>(qw)) * twistQuat.Conjugated();
        double    sw        = static_cast<double>(swingQuat.GetW());
        double    sy        = static_cast<double>(swingQuat.GetY());
        double    sz        = static_cast<double>(swingQuat.GetZ());
        if (sw < 0.0)
        {
            sw = -sw;
            sy = -sy;
            sz = -sz;
        }
        outSwingY = 2.0 * std::atan2(sy, sw);
        outSwingZ = 2.0 * std::atan2(sz, sw);
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Simulation/Physics/Jolt/PhysicsJ.h"
#include "CADacomb/Geometry/Triangle/BaseShapeGenerator.h"

#include "CADacomb/Simulation/Physics/Interface/CollisionShapeFactory.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

TEST_CASE("JointJ/PostCreationLimitsSoftLimitsAndStrainFeedback")
{
    std::unique_ptr<CADacomb::Physics::Physics> physics = std::make_unique<CADacomb::Physics::PhysicsJ>();

    CADacomb::Triangulation armMesh = CADacomb::BaseShapeGenerator::box(2.0f, 0.2f, 0.2f);
    glm::dmat4              armTf   = glm::translate(glm::dmat4(1.0), glm::dvec3(1.0, 2.0, 0.0));
    auto                    armBody = physics->createRigidBody({ physics->getShapeFactory().createMesh(armMesh, false) }, armTf, false);

    auto joint = physics->createJoint(nullptr, armBody, glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 2.0, 0.0)), CADacomb::Physics::JointPreset::Hinge);
    REQUIRE(joint != nullptr);

    joint->setHardLimit(CADacomb::Physics::JointAxis::AngularZ, CADacomb::Physics::HardLimit::makeLimited(-0.8, 0.8));
    joint->setSoftLimit(CADacomb::Physics::JointAxis::AngularZ, CADacomb::Physics::SoftLimit(-0.3, 0.3, 15.0, 2.0));

    physics->step(1.0);

    CADacomb::Physics::JointAxisFeedback fb = joint->getAxisFeedback(CADacomb::Physics::JointAxis::AngularZ);
    CHECK(std::abs(fb.getPosition()) > 0.3);
    CHECK(std::abs(fb.getPosition()) <= 0.9);
    CHECK(fb.getStrain() > 0.0);
    CHECK(fb.getStrain() <= 1.0);
    CHECK(std::abs(fb.getSoftLimitForce()) > 0.0);
    CHECK_FALSE(fb.isBroken());
}

TEST_CASE("JointJ/PerAxisMotorDrivesTargetAndReportsDirectionalForce")
{
    std::unique_ptr<CADacomb::Physics::Physics> physics = std::make_unique<CADacomb::Physics::PhysicsJ>();

    CADacomb::Triangulation armMesh = CADacomb::BaseShapeGenerator::box(1.0f, 0.2f, 0.2f);
    glm::dmat4              armTf   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.5, 0.0, 0.0));
    auto                    armBody = physics->createRigidBody({ physics->getShapeFactory().createMesh(armMesh, false) }, armTf, false);

    auto joint = physics->createJoint(nullptr, armBody, glm::dmat4(1.0), CADacomb::Physics::JointPreset::Hinge);
    REQUIRE(joint != nullptr);

    joint->setMotor(CADacomb::Physics::JointAxis::AngularZ, CADacomb::Physics::JointMotor::makePosition(0.5, 6000.0, 400.0, 5000.0));

    physics->step(2.0);
    CADacomb::Physics::JointAxisFeedback fb = joint->getAxisFeedback(CADacomb::Physics::JointAxis::AngularZ);
    CHECK(fb.getPosition() == Catch::Approx(0.5).margin(0.1));
    CHECK(fb.getMotorForce() > 100.0);
}

TEST_CASE("JointJ/SliderPresetAndLiveReconfiguration")
{
    std::unique_ptr<CADacomb::Physics::Physics> physics = std::make_unique<CADacomb::Physics::PhysicsJ>();
    physics->setGravity(glm::dvec3(9.81, 0.0, 0.0));

    CADacomb::Triangulation boxMesh = CADacomb::BaseShapeGenerator::cube();
    auto                    boxBody = physics->createRigidBody({ physics->getShapeFactory().createMesh(boxMesh, false) }, glm::dmat4(1.0), false);

    auto joint = physics->createJoint(nullptr, boxBody, glm::dmat4(1.0), CADacomb::Physics::JointPreset::Fixed);
    REQUIRE(joint != nullptr);

    physics->step(0.5);
    CHECK(std::abs(joint->getAxisFeedback(CADacomb::Physics::JointAxis::LinearX).getPosition()) < 0.05);

    joint->setHardLimit(CADacomb::Physics::JointAxis::LinearX, CADacomb::Physics::HardLimit::makeLimited(-1.0, 1.5));
    physics->step(1.0);
    CADacomb::Physics::JointAxisFeedback fb = joint->getAxisFeedback(CADacomb::Physics::JointAxis::LinearX);
    CHECK(fb.getPosition() > 1.0);
    CHECK(fb.getPosition() <= 1.6);
}

TEST_CASE("JointJ/JointBreaksUnderExcessiveLoadAndReportsInFeedback")
{
    std::unique_ptr<CADacomb::Physics::Physics> physics = std::make_unique<CADacomb::Physics::PhysicsJ>();

    CADacomb::Triangulation heavyBox = CADacomb::BaseShapeGenerator::cube();
    glm::dmat4              boxTf    = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 3.0, 0.0));
    auto                    body     = physics->createRigidBody({ physics->getShapeFactory().createMesh(heavyBox, false) }, boxTf, false);

    auto joint = physics->createJoint(nullptr, body, boxTf, CADacomb::Physics::JointPreset::Fixed);
    REQUIRE(joint != nullptr);
    joint->setBreakConfig(CADacomb::Physics::JointBreakConfig(10.0, 0.0));

    physics->step(0.5);
    CHECK(joint->isBroken());
    CHECK(joint->getAxisFeedback(CADacomb::Physics::JointAxis::LinearY).isBroken());
    CHECK(body->getTransformation()[3].y < 2.8);

    joint->resetBroken();
    CHECK_FALSE(joint->isBroken());
    CHECK_FALSE(joint->getAxisFeedback(CADacomb::Physics::JointAxis::LinearY).isBroken());
}

TEST_CASE("JointJ/SwingTwistConePresetSupportsLiveSwingTypeChange")
{
    std::unique_ptr<CADacomb::Physics::Physics> physics = std::make_unique<CADacomb::Physics::PhysicsJ>();

    CADacomb::Triangulation boxMesh = CADacomb::BaseShapeGenerator::cube();
    auto                    anchor  = physics->createRigidBody({ physics->getShapeFactory().createMesh(boxMesh, true) }, glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 3.0, 0.0)), true);
    auto                    child   = physics->createRigidBody({ physics->getShapeFactory().createMesh(boxMesh, false) }, glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 1.0, 0.0)), false);

    auto joint = physics->createJoint(anchor, child, glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 2.0, 0.0)), CADacomb::Physics::JointPreset::SwingTwistCone);
    REQUIRE(joint != nullptr);
    CHECK(joint->getSwingType() == CADacomb::Physics::JointSwingType::Cone);

    physics->step(0.5);
    CHECK(child->getTransformation()[3].y > 0.2);

    joint->setSwingType(CADacomb::Physics::JointSwingType::Pyramid);
    CHECK(joint->getSwingType() == CADacomb::Physics::JointSwingType::Pyramid);
    physics->step(0.5);
    CHECK(child->getTransformation()[3].y > 0.2);
}
#endif
