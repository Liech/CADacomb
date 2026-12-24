#pragma once

#include <memory>
#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb::SceneGraph
{
    class PortConnection;
    class PortFactory;
    class SceneGraph;
    class SceneNode;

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
