#pragma once

#include "CADacomb/Core/Binary/Storage/ResourceStore.h"
#include "CADacomb/Scene/SceneGraph/Port/Port.h"
#include "CADacomb/Scene/SceneGraph/PortConnection.h"
#include "CADacomb/Scene/SceneGraph/SceneGraph.h"
#include "CADacomb/Scene/SceneGraph/SceneNode.h"
#include "CADacomb/Core/Util/GUID.h"

#include <glm/glm.hpp>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace CADacomb::Scene
{
    // Abstract scene asset coupled 1:1 via GUID to a SceneNode while querying transforms from SceneGraph.
    class Asset
    {
      public:
        Asset();
        virtual ~Asset();

        virtual std::string getType() const = 0;

        virtual std::vector<std::unique_ptr<SceneGraph::Port>> createPorts() const;
        virtual bool                                           canConnect(const SceneGraph::PortConnection& connection, const Asset& otherAsset) const;
        virtual void                                           onConnect(const SceneGraph::PortConnection& connection);
        virtual void                                           onDisconnect(const SceneGraph::PortConnection& connection);

        glm::dmat4                                 getWorldTransform() const;
        std::weak_ptr<const SceneGraph::SceneNode> getSceneNode() const;

        virtual nlohmann::json toJson(ResourceStore& resourceStore) const;
        virtual void           fromJson(const nlohmann::json& json, const ResourceStore& resourceStore);

        void                                        setId(const GUID& id);
        const GUID&                                 getId() const;
        virtual void                                setName(const std::string& name);
        const std::string&                          getName() const;
        void                                        setSceneGraph(const std::weak_ptr<const SceneGraph::SceneGraph>& sceneGraph);
        std::weak_ptr<const SceneGraph::SceneGraph> getSceneGraph() const;

      private:
        GUID                                        id;
        std::string                                 name = "Asset";
        std::weak_ptr<const SceneGraph::SceneGraph> sceneGraph;
    };
}
