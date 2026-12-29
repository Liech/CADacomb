#pragma once

#include "CADacomb/Simulation/Physics/Interface/Joint.h"
#include "CADacomb/Simulation/Physics/Joint/HardLimit.h"
#include "CADacomb/Simulation/Physics/Joint/JointAxisFeedback.h"
#include "CADacomb/Simulation/Physics/Joint/JointBreakConfig.h"
#include "CADacomb/Simulation/Physics/Joint/JointMotor.h"
#include "CADacomb/Simulation/Physics/Joint/SoftLimit.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Constraints/MotorSettings.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <array>
#include <glm/glm.hpp>
#include <memory>

namespace CADacomb::Physics
{
    // Jolt Physics generic 6-DOF joint implementation supporting live per-axis limits, motors, breaking, and directional force feedback.
    class JointJ final : public Joint
    {
      public:
        JointJ(std::shared_ptr<JPH::PhysicsSystem> physicsSystem, JPH::Body& body1, JPH::Body& body2, const glm::dmat4& jointWorldTransform, JointPreset preset);
        virtual ~JointJ();

        bool isEnabled() const override;
        void setEnabled(bool enabled) override;

        JointSwingType getSwingType() const override;
        void           setSwingType(JointSwingType swingType) override;

        void applyPreset(JointPreset preset) override;

        HardLimit getHardLimit(JointAxis axis) const override;
        void      setHardLimit(JointAxis axis, const HardLimit& hardLimit) override;

        SoftLimit getSoftLimit(JointAxis axis) const override;
        void      setSoftLimit(JointAxis axis, const SoftLimit& softLimit) override;

        JointMotor getMotor(JointAxis axis) const override;
        void       setMotor(JointAxis axis, const JointMotor& motor) override;

        double getFriction(JointAxis axis) const override;
        void   setFriction(JointAxis axis, double maxFriction) override;

        JointBreakConfig getBreakConfig() const override;
        void             setBreakConfig(const JointBreakConfig& config) override;
        bool             isBroken() const override;
        void             resetBroken() override;

        JointAxisFeedback getAxisFeedback(JointAxis axis) const override;
        double            getReactionForce() const override;
        double            getReactionTorque() const override;

        void preStepSoftLimits();
        void postStepFeedbackAndBreaking(double deltaTime);

      private:
        void syncAllToConstraint();
        void syncLimitsToConstraint();
        void syncMotorsToConstraint();
        void syncFrictionToConstraint();
        void sampleAxisKinematics(std::array<double, 6>& outPositions, std::array<double, 6>& outVelocities, std::array<JPH::Vec3, 3>& outWorldAxes) const;
        void applyAxisForce(JPH::Body* body1, JPH::Body* body2, JPH::Vec3Arg worldAxis, double force) const;
        void applyAxisTorque(JPH::Body* body1, JPH::Body* body2, JPH::Vec3Arg worldAxis, double torque) const;

        static JPH::MotorSettings toJoltMotorSettings(const JointMotor& motor);
        static JPH::EMotorState   toJoltMotorState(JointMotorMode mode);
        static JPH::ESwingType    toJoltSwingType(JointSwingType type);
        static void               decomposeSwingTwistX(JPH::QuatArg q, double& outTwistX, double& outSwingY, double& outSwingZ);

        std::weak_ptr<JPH::PhysicsSystem> physicsSystem;
        JPH::Ref<JPH::SixDOFConstraint>   constraint;
        JointSwingType                    swingType      = JointSwingType::Pyramid;
        bool                              enabled        = true;
        bool                              broken         = false;
        double                            reactionForce  = 0.0;
        double                            reactionTorque = 0.0;
        JointBreakConfig                  breakConfig;
        std::array<HardLimit, 6>          hardLimits;
        std::array<SoftLimit, 6>          softLimits;
        std::array<JointMotor, 6>         motors;
        std::array<double, 6>             frictions;
        std::array<JointAxisFeedback, 6>  feedback;
    };
}
