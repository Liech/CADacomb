#pragma once

#include <string>

namespace CADacomb::Physics
{
    // Swing limit geometry for AngularY and AngularZ on a generic 6-DOF joint.
    enum class JointSwingType
    {
        Pyramid,
        Cone
    };

    std::string    toString(JointSwingType swingType);
    JointSwingType jointSwingTypeFromString(const std::string& value);
}
