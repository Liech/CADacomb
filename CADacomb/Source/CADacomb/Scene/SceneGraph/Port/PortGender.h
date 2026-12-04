#pragma once

#include <string>

namespace CADacomb::SceneGraph
{
    // Connector polarity determining which ports can mate with each other.
    enum class PortGender
    {
        Male,
        Female,
        Neutral
    };

    std::string toString(PortGender gender);
    PortGender  portGenderFromString(const std::string& value);
}
