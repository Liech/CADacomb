#pragma once

#include "CADacomb/Core/Util/GUID.h"

#include <glm/glm.hpp>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace CADacomb
{
    class ResourceStore;
}

namespace CADacomb::SceneGraph
{
    class Port;
    class SceneGraph;
}

namespace CADacomb::Scene
{
    // Abstract scene asset owning its Ports while querying world transforms from SceneGraph.
    class Asset
    {
      public:
        Asset();
        virtual ~Asset();

        virtual std::string getType() const = 0;

        void                                                  addPort(std::shared_ptr<SceneGraph::Port> port);
        bool                                                  removePort(const GUID& portId);
        std::weak_ptr<SceneGraph::Port>                       getPort(const GUID& portId);
        std::weak_ptr<const SceneGraph::Port>                 getPort(const GUID& portId) const;
        const std::vector<std::shared_ptr<SceneGraph::Port>>& getPorts() const;

        glm::dmat4 getWorldTransform() const;

        virtual nlohmann::json toJson(ResourceStore& resourceStore) const;
        virtual void           fromJson(const nlohmann::json& json, const ResourceStore& resourceStore);

        void                                        setId(const GUID& id);
        const GUID&                                 getId() const;
        virtual void                                setName(const std::string& name);
        const std::string&                          getName() const;
        void                                        setSceneGraph(const std::weak_ptr<const SceneGraph::SceneGraph>& sceneGraph);
        std::weak_ptr<const SceneGraph::SceneGraph> getSceneGraph() const;

        static void setThreadSceneGraphOverride(const std::weak_ptr<const SceneGraph::SceneGraph>& sceneGraph);

      private:
        GUID                                           id;
        std::string                                    name = "Asset";
        std::vector<std::shared_ptr<SceneGraph::Port>> ports;
        std::weak_ptr<const SceneGraph::SceneGraph>    sceneGraph;
    };
}
