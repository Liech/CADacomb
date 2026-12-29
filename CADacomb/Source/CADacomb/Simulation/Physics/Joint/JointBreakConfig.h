#pragma once

namespace CADacomb::Physics
{
    // Force and torque failure thresholds for breakable joints.
    class JointBreakConfig final
    {
      public:
        JointBreakConfig();
        JointBreakConfig(double maxForce, double maxTorque);
        virtual ~JointBreakConfig();

        bool isEnabled() const;
        void setEnabled(bool enabled);

        double getMaxForce() const;
        void   setMaxForce(double maxForce);
        double getMaxTorque() const;
        void   setMaxTorque(double maxTorque);

      private:
        bool   enabled   = false;
        double maxForce  = 0.0;
        double maxTorque = 0.0;
    };
}
