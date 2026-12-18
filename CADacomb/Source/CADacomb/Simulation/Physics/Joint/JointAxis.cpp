#include "CADacomb/Simulation/Physics/Joint/JointAxis.h"

#include <stdexcept>

namespace CADacomb::Physics
{
    bool isLinearAxis(JointAxis axis)
    {
        return axis == JointAxis::LinearX || axis == JointAxis::LinearY || axis == JointAxis::LinearZ;
    }

    bool isAngularAxis(JointAxis axis)
    {
        return !isLinearAxis(axis);
    }

    size_t jointAxisIndex(JointAxis axis)
    {
        return static_cast<size_t>(axis);
    }

    std::string toString(JointAxis axis)
    {
        switch (axis)
        {
            case JointAxis::LinearX:
                return "LinearX";
            case JointAxis::LinearY:
                return "LinearY";
            case JointAxis::LinearZ:
                return "LinearZ";
            case JointAxis::AngularX:
                return "AngularX";
            case JointAxis::AngularY:
                return "AngularY";
            case JointAxis::AngularZ:
                return "AngularZ";
        }
        throw std::invalid_argument("Unknown JointAxis");
    }

    JointAxis jointAxisFromString(const std::string& value)
    {
        if (value == "LinearX")
        {
            return JointAxis::LinearX;
        }
        if (value == "LinearY")
        {
            return JointAxis::LinearY;
        }
        if (value == "LinearZ")
        {
            return JointAxis::LinearZ;
        }
        if (value == "AngularX")
        {
            return JointAxis::AngularX;
        }
        if (value == "AngularY")
        {
            return JointAxis::AngularY;
        }
        if (value == "AngularZ")
        {
            return JointAxis::AngularZ;
        }
        throw std::invalid_argument("Invalid JointAxis string: " + value);
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("JointAxis/HelpersAndStringRoundTrip")
{
    CHECK(CADacomb::Physics::isLinearAxis(CADacomb::Physics::JointAxis::LinearX));
    CHECK(CADacomb::Physics::isAngularAxis(CADacomb::Physics::JointAxis::AngularZ));
    CHECK(CADacomb::Physics::jointAxisIndex(CADacomb::Physics::JointAxis::AngularZ) == 5);
    CHECK(CADacomb::Physics::jointAxisFromString(CADacomb::Physics::toString(CADacomb::Physics::JointAxis::LinearY)) == CADacomb::Physics::JointAxis::LinearY);
    CHECK(CADacomb::Physics::jointAxisFromString(CADacomb::Physics::toString(CADacomb::Physics::JointAxis::AngularX)) == CADacomb::Physics::JointAxis::AngularX);
    CHECK_THROWS_AS(CADacomb::Physics::jointAxisFromString("BadAxis"), std::invalid_argument);
}
#endif
