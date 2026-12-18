#include "CADacomb/Simulation/Physics/Joint/JointDofMode.h"

#include <stdexcept>

namespace CADacomb::Physics
{
    std::string toString(JointDofMode mode)
    {
        switch (mode)
        {
            case JointDofMode::Free:
                return "Free";
            case JointDofMode::Locked:
                return "Locked";
            case JointDofMode::Limited:
                return "Limited";
        }
        throw std::invalid_argument("Unknown JointDofMode");
    }

    JointDofMode jointDofModeFromString(const std::string& value)
    {
        if (value == "Free")
        {
            return JointDofMode::Free;
        }
        if (value == "Locked")
        {
            return JointDofMode::Locked;
        }
        if (value == "Limited")
        {
            return JointDofMode::Limited;
        }
        throw std::invalid_argument("Invalid JointDofMode string: " + value);
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("JointDofMode/StringRoundTrip")
{
    CHECK(CADacomb::Physics::jointDofModeFromString(CADacomb::Physics::toString(CADacomb::Physics::JointDofMode::Free)) == CADacomb::Physics::JointDofMode::Free);
    CHECK(CADacomb::Physics::jointDofModeFromString(CADacomb::Physics::toString(CADacomb::Physics::JointDofMode::Locked)) == CADacomb::Physics::JointDofMode::Locked);
    CHECK(CADacomb::Physics::jointDofModeFromString(CADacomb::Physics::toString(CADacomb::Physics::JointDofMode::Limited)) == CADacomb::Physics::JointDofMode::Limited);
    CHECK_THROWS_AS(CADacomb::Physics::jointDofModeFromString("Other"), std::invalid_argument);
}
#endif
