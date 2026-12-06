#pragma once

#include <string>

namespace CADacomb::Physics
{
    // Motor control mode for an actuated joint degree of freedom.
    enum class JointMotorMode
    {
        Off,
        Velocity,
        Position
    };

    std::string    toString(JointMotorMode mode);
    JointMotorMode jointMotorModeFromString(const std::string& value);
}
