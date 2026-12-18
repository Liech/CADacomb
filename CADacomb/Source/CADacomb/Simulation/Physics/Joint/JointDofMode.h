#pragma once

#include <string>

namespace CADacomb::Physics
{
    // Constraint mode for an individual joint degree of freedom.
    enum class JointDofMode
    {
        Free,
        Locked,
        Limited
    };

    std::string  toString(JointDofMode mode);
    JointDofMode jointDofModeFromString(const std::string& value);
}
