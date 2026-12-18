#include "CADacomb/Simulation/Physics/Joint/JointPreset.h"

#include <stdexcept>

namespace CADacomb::Physics
{
    std::string toString(JointPreset preset)
    {
        switch (preset)
        {
            case JointPreset::Fixed:
                return "Fixed";
            case JointPreset::Hinge:
                return "Hinge";
            case JointPreset::Slider:
                return "Slider";
            case JointPreset::BallSocket:
                return "BallSocket";
            case JointPreset::SwingTwistCone:
                return "SwingTwistCone";
            case JointPreset::Free:
                return "Free";
        }
        throw std::invalid_argument("Unknown JointPreset");
    }

    JointPreset jointPresetFromString(const std::string& value)
    {
        if (value == "Fixed")
        {
            return JointPreset::Fixed;
        }
        if (value == "Hinge")
        {
            return JointPreset::Hinge;
        }
        if (value == "Slider")
        {
            return JointPreset::Slider;
        }
        if (value == "BallSocket")
        {
            return JointPreset::BallSocket;
        }
        if (value == "SwingTwistCone")
        {
            return JointPreset::SwingTwistCone;
        }
        if (value == "Free")
        {
            return JointPreset::Free;
        }
        throw std::invalid_argument("Invalid JointPreset string: " + value);
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("JointPreset/StringRoundTrip")
{
    CHECK(CADacomb::Physics::jointPresetFromString(CADacomb::Physics::toString(CADacomb::Physics::JointPreset::Fixed)) == CADacomb::Physics::JointPreset::Fixed);
    CHECK(CADacomb::Physics::jointPresetFromString(CADacomb::Physics::toString(CADacomb::Physics::JointPreset::Hinge)) == CADacomb::Physics::JointPreset::Hinge);
    CHECK(CADacomb::Physics::jointPresetFromString(CADacomb::Physics::toString(CADacomb::Physics::JointPreset::Slider)) == CADacomb::Physics::JointPreset::Slider);
    CHECK(CADacomb::Physics::jointPresetFromString(CADacomb::Physics::toString(CADacomb::Physics::JointPreset::BallSocket)) == CADacomb::Physics::JointPreset::BallSocket);
    CHECK(CADacomb::Physics::jointPresetFromString(CADacomb::Physics::toString(CADacomb::Physics::JointPreset::SwingTwistCone)) == CADacomb::Physics::JointPreset::SwingTwistCone);
    CHECK(CADacomb::Physics::jointPresetFromString(CADacomb::Physics::toString(CADacomb::Physics::JointPreset::Free)) == CADacomb::Physics::JointPreset::Free);
    CHECK_THROWS_AS(CADacomb::Physics::jointPresetFromString("BadPreset"), std::invalid_argument);
}
#endif
