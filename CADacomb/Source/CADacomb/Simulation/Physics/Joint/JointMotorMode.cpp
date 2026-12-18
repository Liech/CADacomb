#include "CADacomb/Simulation/Physics/Joint/JointMotorMode.h"

#include <stdexcept>

namespace CADacomb::Physics
{
    std::string toString(JointMotorMode mode)
    {
        switch (mode)
        {
            case JointMotorMode::Off:
                return "Off";
            case JointMotorMode::Velocity:
                return "Velocity";
            case JointMotorMode::Position:
                return "Position";
        }
        throw std::invalid_argument("Unknown JointMotorMode");
    }

    JointMotorMode jointMotorModeFromString(const std::string& value)
    {
        if (value == "Off")
        {
            return JointMotorMode::Off;
        }
        if (value == "Velocity")
        {
            return JointMotorMode::Velocity;
        }
        if (value == "Position")
        {
            return JointMotorMode::Position;
        }
        throw std::invalid_argument("Invalid JointMotorMode string: " + value);
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("JointMotorMode/StringRoundTrip")
{
    CHECK(CADacomb::Physics::jointMotorModeFromString(CADacomb::Physics::toString(CADacomb::Physics::JointMotorMode::Off)) == CADacomb::Physics::JointMotorMode::Off);
    CHECK(CADacomb::Physics::jointMotorModeFromString(CADacomb::Physics::toString(CADacomb::Physics::JointMotorMode::Velocity)) == CADacomb::Physics::JointMotorMode::Velocity);
    CHECK(CADacomb::Physics::jointMotorModeFromString(CADacomb::Physics::toString(CADacomb::Physics::JointMotorMode::Position)) == CADacomb::Physics::JointMotorMode::Position);
    CHECK_THROWS_AS(CADacomb::Physics::jointMotorModeFromString("Invalid"), std::invalid_argument);
}
#endif
