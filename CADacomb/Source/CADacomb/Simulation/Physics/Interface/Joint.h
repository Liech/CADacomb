#pragma once

#include "CADacomb/Simulation/Physics/Joint/HardLimit.h"
#include "CADacomb/Simulation/Physics/Joint/JointAxis.h"
#include "CADacomb/Simulation/Physics/Joint/JointAxisFeedback.h"
#include "CADacomb/Simulation/Physics/Joint/JointBreakConfig.h"
#include "CADacomb/Simulation/Physics/Joint/JointMotor.h"
#include "CADacomb/Simulation/Physics/Joint/JointPreset.h"
#include "CADacomb/Simulation/Physics/Joint/JointSwingType.h"
#include "CADacomb/Simulation/Physics/Joint/SoftLimit.h"

namespace CADacomb::Physics
{
    // Abstract interface for a generic 6-DOF joint with live per-axis hard/soft limits, motors, friction, breaking, and directional force feedback.
    class Joint
    {
      public:
        Joint();
        virtual ~Joint();

        virtual bool isEnabled() const        = 0;
        virtual void setEnabled(bool enabled) = 0;

        virtual JointSwingType getSwingType() const                   = 0;
        virtual void           setSwingType(JointSwingType swingType) = 0;

        virtual void applyPreset(JointPreset preset) = 0;

        virtual HardLimit getHardLimit(JointAxis axis) const                       = 0;
        virtual void      setHardLimit(JointAxis axis, const HardLimit& hardLimit) = 0;

        virtual SoftLimit getSoftLimit(JointAxis axis) const                       = 0;
        virtual void      setSoftLimit(JointAxis axis, const SoftLimit& softLimit) = 0;

        virtual JointMotor getMotor(JointAxis axis) const                    = 0;
        virtual void       setMotor(JointAxis axis, const JointMotor& motor) = 0;

        virtual double getFriction(JointAxis axis) const               = 0;
        virtual void   setFriction(JointAxis axis, double maxFriction) = 0;

        virtual JointBreakConfig getBreakConfig() const                         = 0;
        virtual void             setBreakConfig(const JointBreakConfig& config) = 0;
        virtual bool             isBroken() const                               = 0;
        virtual void             resetBroken()                                  = 0;

        virtual JointAxisFeedback getAxisFeedback(JointAxis axis) const = 0;
        virtual double            getReactionForce() const              = 0;
        virtual double            getReactionTorque() const             = 0;
    };
}
