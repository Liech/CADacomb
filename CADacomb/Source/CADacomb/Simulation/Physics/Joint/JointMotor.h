#pragma once

#include "CADacomb/Simulation/Physics/Joint/JointMotorMode.h"

namespace CADacomb::Physics
{
    // Independent PD position or velocity motor configuration for a single joint axis.
    class JointMotor final
    {
      public:
        JointMotor();
        virtual ~JointMotor();

        static JointMotor makeOff();
        static JointMotor makePosition(double targetPosition, double stiffness, double damping, double maxForce);
        static JointMotor makeVelocity(double targetVelocity, double maxForce);

        JointMotorMode getMode() const;
        void           setMode(JointMotorMode mode);

        double getTargetPosition() const;
        void   setTargetPosition(double targetPosition);
        double getTargetVelocity() const;
        void   setTargetVelocity(double targetVelocity);

        double getStiffness() const;
        void   setStiffness(double stiffness);
        double getDamping() const;
        void   setDamping(double damping);

        double getMaxForce() const;
        void   setMaxForce(double maxForce);

      private:
        JointMotorMode mode           = JointMotorMode::Off;
        double         targetPosition = 0.0;
        double         targetVelocity = 0.0;
        double         stiffness      = 100.0;
        double         damping        = 10.0;
        double         maxForce       = 1000.0;
    };
}
