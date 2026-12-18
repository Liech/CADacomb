#pragma once

#include <cstddef>
#include <string>

namespace CADacomb::Physics
{
    // Individual translational or rotational degree of freedom on a joint.
    enum class JointAxis
    {
        LinearX,
        LinearY,
        LinearZ,
        AngularX,
        AngularY,
        AngularZ
    };

    bool        isLinearAxis(JointAxis axis);
    bool        isAngularAxis(JointAxis axis);
    size_t      jointAxisIndex(JointAxis axis);
    std::string toString(JointAxis axis);
    JointAxis   jointAxisFromString(const std::string& value);
}
