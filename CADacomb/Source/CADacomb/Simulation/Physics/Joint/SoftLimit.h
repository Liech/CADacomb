#pragma once

#include "CADacomb/Simulation/Physics/Joint/HardLimit.h"

namespace CADacomb::Physics
{
    // Compliant spring-damper soft limit zone for a single joint axis, independent of HardLimit.
    class SoftLimit final
    {
      public:
        SoftLimit();
        SoftLimit(double minValue, double maxValue, double stiffness, double damping);
        virtual ~SoftLimit();

        double computeForce(double value, double velocity) const;
        double computeStrain(double value, const HardLimit& hardLimit) const;

        bool isEnabled() const;
        void setEnabled(bool enabled);

        double getMin() const;
        void   setMin(double minValue);
        double getMax() const;
        void   setMax(double maxValue);

        double getStiffness() const;
        void   setStiffness(double stiffness);
        double getDamping() const;
        void   setDamping(double damping);

      private:
        bool   enabled   = false;
        double minValue  = 0.0;
        double maxValue  = 0.0;
        double stiffness = 0.0;
        double damping   = 0.0;
    };
}
