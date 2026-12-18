#pragma once

#include <string>

namespace CADacomb::Physics
{
    // Standard DOF presets that configure the 6 axes of a generic Joint.
    enum class JointPreset
    {
        Fixed,
        Hinge,
        Slider,
        BallSocket,
        SwingTwistCone,
        Free
    };

    std::string toString(JointPreset preset);
    JointPreset jointPresetFromString(const std::string& value);
}
