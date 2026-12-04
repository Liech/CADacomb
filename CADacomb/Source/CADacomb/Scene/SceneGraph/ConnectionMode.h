#pragma once

#include <string>

namespace CADacomb::SceneGraph
{
    // Semantics of a PortConnection: Attach drives child world transform; Link is non-transforming.
    enum class ConnectionMode
    {
        Attach,
        Link
    };

    std::string    toString(ConnectionMode mode);
    ConnectionMode connectionModeFromString(const std::string& value);
}
