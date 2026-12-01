#pragma once

namespace CADacomb::SceneGraph
{
    // Semantics of a PortConnection: Attach drives child world transform; Link is non-transforming.
    enum class ConnectionMode
    {
        Attach,
        Link
    };
}
