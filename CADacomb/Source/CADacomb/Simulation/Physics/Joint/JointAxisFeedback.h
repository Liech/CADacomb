#pragma once

namespace CADacomb::Physics
{
    // Per-axis kinematic and force/torque telemetry reported by a simulated joint after each physics step.
    class JointAxisFeedback final
    {
      public:
        JointAxisFeedback();
        virtual ~JointAxisFeedback();

        double getPosition() const;
        void   setPosition(double position);
        double getVelocity() const;
        void   setVelocity(double velocity);

        double getMotorForce() const;
        void   setMotorForce(double motorForce);
        double getLimitForce() const;
        void   setLimitForce(double limitForce);
        double getSoftLimitForce() const;
        void   setSoftLimitForce(double softLimitForce);

        double getStrain() const;
        void   setStrain(double strain);

        bool isBroken() const;
        void setBroken(bool broken);

      private:
        double position       = 0.0;
        double velocity       = 0.0;
        double motorForce     = 0.0;
        double limitForce     = 0.0;
        double softLimitForce = 0.0;
        double strain         = 0.0;
        bool   broken         = false;
    };
}
