#pragma once

#include "CADacomb/Core/Util/GUID.h"

#include <glm/glm.hpp>
#include <memory>
#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb
{
    class ResourceStore;
}

namespace CADacomb::SceneGraph
{
    class Port;
    class PortConnection;
    class PortFactory;
    class SceneGraph;
    class SceneNode;
}

namespace CADacomb::Scene
{
    class Asset;
    class AssetFactory;
    class UndoSnapshot;

    // Coordinates SceneGraph nodes and Assets with matching GUIDs, dispatching lifecycle and port updates.
    class AssetRegistry
    {
      public:
        AssetRegistry();
        virtual ~AssetRegistry();

        std::weak_ptr<const SceneGraph::SceneGraph> getSceneGraph() const;

        void                                       addAsset(std::shared_ptr<Asset> asset);
        bool                                       removeAsset(const GUID& assetId);
        std::weak_ptr<Asset>                       getAsset(const GUID& assetId);
        std::weak_ptr<const Asset>                 getAsset(const GUID& assetId) const;
        const std::vector<std::shared_ptr<Asset>>& getAssets() const;

        bool                                 addPort(const GUID& assetId, std::unique_ptr<SceneGraph::Port> port);
        bool                                 removePort(const GUID& assetId, const GUID& portId);
        std::weak_ptr<SceneGraph::SceneNode> getSceneNode(const GUID& assetId);

        bool canConnect(const SceneGraph::PortConnection& connection) const;
        bool connect(const SceneGraph::PortConnection& connection);
        bool disconnect(const GUID& connectionId);
        bool updateConnectionParameters(const GUID& connectionId, const std::vector<double>& parentParameters, const std::vector<double>& childParameters);
        bool updateConnectionLocalOffset(const GUID& connectionId, const glm::dmat4& localOffset);

        nlohmann::json toJson(ResourceStore& resourceStore) const;
        void           fromJson(const nlohmann::json& json, const AssetFactory& assetFactory, const SceneGraph::PortFactory& portFactory, const ResourceStore& resourceStore);

        UndoSnapshot createUndoSnapshot(const std::vector<GUID>& assetIds = {}) const;
        UndoSnapshot createFullUndoSnapshot() const;
        void         restoreUndoSnapshot(const UndoSnapshot& snapshot, const AssetFactory& assetFactory, const SceneGraph::PortFactory& portFactory);

      private:
        void notifyConnected(const SceneGraph::PortConnection& connection);
        void notifyDisconnected(const SceneGraph::PortConnection& connection);

        std::shared_ptr<SceneGraph::SceneGraph> sceneGraph;
        std::vector<std::shared_ptr<Asset>>     assets;
    };
}
