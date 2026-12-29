#pragma once

#include "CADacomb/Simulation/Physics/Joint/JointDofMode.h"

namespace CADacomb::Physics
{
    // Rigid mechanical or anatomical stop limits for a single joint axis.
    class HardLimit final
    {
      public:
        HardLimit();
        HardLimit(JointDofMode mode, double minValue, double maxValue);
        virtual ~HardLimit();

        static HardLimit makeFree();
        static HardLimit makeLocked();
        static HardLimit makeLimited(double minValue, double maxValue);

        JointDofMode getMode() const;
        void         setMode(JointDofMode mode);

        double getMin() const;
        void   setMin(double minValue);
        double getMax() const;
        void   setMax(double maxValue);

      private:
        JointDofMode mode     = JointDofMode::Free;
        double       minValue = 0.0;
        double       maxValue = 0.0;
    };
}
