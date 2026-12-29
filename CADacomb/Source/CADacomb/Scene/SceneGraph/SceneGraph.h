#pragma once

#include "CADacomb/Core/Util/GUID.h"

#include <cstddef>
#include <functional>
#include <glm/glm.hpp>
#include <memory>
#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb::Scene
{
    class AssetRegistry;
}

namespace CADacomb::SceneGraph
{
    enum class ConnectionMode;
    class Port;
    class PortConnection;

    // Stores PortConnections between Assets in its AssetRegistry, validates topology, and computes world transforms.
    class SceneGraph final
    {
      public:
        SceneGraph();
        virtual ~SceneGraph();

        Scene::AssetRegistry&       getAssets();
        const Scene::AssetRegistry& getAssets() const;
        std::vector<GUID>           getAssets(const GUID& rootId, bool stopOnRoadblocks) const;
        GUID                        getPortOwner(const GUID& portId) const;

        bool                                canConnect(const PortConnection& connection) const;
        bool                                connect(const PortConnection& connection);
        bool                                disconnect(const GUID& connectionId);
        size_t                              disconnectPort(const GUID& ownerId, const GUID& portId);
        size_t                              disconnectOwner(const GUID& ownerId);
        void                                clear();
        bool                                updateConnectionParameters(const GUID& connectionId, const std::vector<double>& parentParameters, const std::vector<double>& childParameters);
        bool                                updateConnectionLocalOffset(const GUID& connectionId, const glm::dmat4& localOffset);
        bool                                isAncestor(const GUID& potentialAncestorId, const GUID& nodeId) const;
        size_t                              getConnectionCount(const GUID& ownerId, const GUID& portId, ConnectionMode mode) const;
        std::weak_ptr<PortConnection>       getConnection(const GUID& connectionId);
        std::weak_ptr<const PortConnection> getConnection(const GUID& connectionId) const;
        const std::vector<std::shared_ptr<PortConnection>>& getConnections() const;
        std::weak_ptr<const PortConnection>                 getParentAttachment(const GUID& childId) const;
        std::vector<std::weak_ptr<const PortConnection>>    getChildAttachments(const GUID& parentId) const;
        std::vector<std::weak_ptr<const PortConnection>>    getConnections(const GUID& ownerId) const;
        std::vector<std::weak_ptr<const PortConnection>>    getConnections(const GUID& ownerId, const GUID& portId) const;

        glm::dmat4 getWorldTransform(const GUID& ownerId) const;
        glm::dmat4 getPortWorldTransform(const GUID& ownerId, const GUID& portId, const std::vector<double>& parameters) const;

        size_t getTopologyRevision() const;
        size_t getTransformRevision() const;

        nlohmann::json toJson() const;
        void           fromJson(const nlohmann::json& json);

      private:
        std::shared_ptr<const Port> findPort(const GUID& ownerId, const GUID& portId) const;
        size_t                      removeConnectionsWhere(const std::function<bool(const PortConnection&)>& predicate);

        std::unique_ptr<Scene::AssetRegistry>        assets;
        std::vector<std::shared_ptr<PortConnection>> connections;
        size_t                                       topologyRevision  = 0;
        size_t                                       transformRevision = 0;
    };
}
