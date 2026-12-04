#include "PortGender.h"

#include <stdexcept>

namespace CADacomb::SceneGraph
{
    std::string toString(PortGender gender)
    {
        if (gender == PortGender::Male)
        {
            return "Male";
        }
        if (gender == PortGender::Female)
        {
            return "Female";
        }
        return "Neutral";
    }

    PortGender portGenderFromString(const std::string& value)
    {
        if (value == "Male")
        {
            return PortGender::Male;
        }
        if (value == "Female")
        {
            return PortGender::Female;
        }
        if (value == "Neutral")
        {
            return PortGender::Neutral;
        }
        throw std::runtime_error("Unknown PortGender: " + value);
    }
}
