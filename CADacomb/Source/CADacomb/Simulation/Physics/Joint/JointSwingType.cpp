#include "CADacomb/Simulation/Physics/Joint/JointSwingType.h"

#include <stdexcept>

namespace CADacomb::Physics
{
    std::string toString(JointSwingType swingType)
    {
        switch (swingType)
        {
            case JointSwingType::Pyramid:
                return "Pyramid";
            case JointSwingType::Cone:
                return "Cone";
        }
        throw std::invalid_argument("Unknown JointSwingType");
    }

    JointSwingType jointSwingTypeFromString(const std::string& value)
    {
        if (value == "Pyramid")
        {
            return JointSwingType::Pyramid;
        }
        if (value == "Cone")
        {
            return JointSwingType::Cone;
        }
        throw std::invalid_argument("Invalid JointSwingType string: " + value);
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("JointSwingType/StringRoundTrip")
{
    CHECK(CADacomb::Physics::jointSwingTypeFromString(CADacomb::Physics::toString(CADacomb::Physics::JointSwingType::Pyramid)) == CADacomb::Physics::JointSwingType::Pyramid);
    CHECK(CADacomb::Physics::jointSwingTypeFromString(CADacomb::Physics::toString(CADacomb::Physics::JointSwingType::Cone)) == CADacomb::Physics::JointSwingType::Cone);
    CHECK_THROWS_AS(CADacomb::Physics::jointSwingTypeFromString("Bad"), std::invalid_argument);
}
#endif
