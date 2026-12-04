#include "ConnectionMode.h"

#include <stdexcept>

namespace CADacomb::SceneGraph
{
    std::string toString(ConnectionMode mode)
    {
        if (mode == ConnectionMode::Attach)
        {
            return "Attach";
        }
        return "Link";
    }

    ConnectionMode connectionModeFromString(const std::string& value)
    {
        if (value == "Attach")
        {
            return ConnectionMode::Attach;
        }
        if (value == "Link")
        {
            return ConnectionMode::Link;
        }
        throw std::runtime_error("Unknown ConnectionMode: " + value);
    }
}
