#pragma once

#include "CADacomb/Scene/SceneGraph/Port/PortFactory.h"
#include "CADacomb/Scene/SceneGraph/PortConnection.h"
#include "CADacomb/Scene/SceneGraph/SceneNode.h"

#include <memory>
#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb::SceneGraph
{
    class SceneGraph;

    // Serializes and deserializes SceneGraph nodes and port connections to and from JSON.
    class SceneGraphSerialization
    {
      public:
        SceneGraphSerialization();
        virtual ~SceneGraphSerialization();

        static nlohmann::json toJson(const SceneGraph& graph);
        static void           fromJson(const nlohmann::json&                    json,
                                       const PortFactory&                       portFactory,
                                       std::shared_ptr<SceneNode>&              outRootNode,
                                       std::vector<std::shared_ptr<SceneNode>>& outNodes,
                                       std::vector<PortConnection>&             outConnections);
    };
}
