#pragma once

#include "CADacomb/Scene/SceneGraph/ConnectionMode.h"
#include "CADacomb/Core/Util/GUID.h"

#include <cstddef>

namespace CADacomb::SceneGraph
{
    class PortConnection;
    class SceneGraph;

    // Validates port compatibility, slot capacities, and acyclic topology for SceneGraph connections.
    class SceneGraphValidation
    {
      public:
        SceneGraphValidation();
        virtual ~SceneGraphValidation();

        static bool   canConnect(const SceneGraph& graph, const PortConnection& connection);
        static bool   isAncestor(const SceneGraph& graph, const GUID& potentialAncestorId, const GUID& nodeId);
        static size_t getConnectionCount(const SceneGraph& graph, const GUID& nodeId, const GUID& portId, ConnectionMode mode);
    };
}
