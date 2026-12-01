#pragma once

#include "CADacomb/Scene/SceneGraph/Port/PortFactory.h"
#include "CADacomb/Scene/SceneGraph/PortConnection.h"
#include "CADacomb/Scene/SceneGraph/SceneNode.h"
#include "CADacomb/Util/GUID.h"

#include <cstddef>
#include <glm/glm.hpp>
#include <memory>
#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb::SceneGraph
{
    // Forest of SceneNodes connected via compatible Ports where Attach connections drive world poses.
    class SceneGraph
    {
      public:
        SceneGraph();
        virtual ~SceneGraph();

        void                                           addNode(std::unique_ptr<SceneNode> node);
        bool                                           removeNode(const GUID& nodeId);
        std::weak_ptr<SceneNode>                       getRootNode();
        std::weak_ptr<const SceneNode>                 getRootNode() const;
        std::weak_ptr<SceneNode>                       getNode(const GUID& nodeId);
        std::weak_ptr<const SceneNode>                 getNode(const GUID& nodeId) const;
        const std::vector<std::shared_ptr<SceneNode>>& getNodes() const;

        bool                                                canConnect(const PortConnection& connection) const;
        bool                                                connect(const PortConnection& connection);
        bool                                                disconnect(const GUID& connectionId);
        std::weak_ptr<PortConnection>                       getConnection(const GUID& connectionId);
        std::weak_ptr<const PortConnection>                 getConnection(const GUID& connectionId) const;
        const std::vector<std::shared_ptr<PortConnection>>& getConnections() const;
        std::weak_ptr<const PortConnection>                 getParentAttachment(const GUID& childNodeId) const;
        std::vector<std::weak_ptr<const PortConnection>>    getChildAttachments(const GUID& parentNodeId) const;
        std::vector<std::weak_ptr<const PortConnection>>    getConnections(const GUID& nodeId) const;
        std::vector<std::weak_ptr<const PortConnection>>    getConnections(const GUID& nodeId, const GUID& portId) const;

        glm::dmat4 getWorldTransform(const GUID& nodeId) const;
        glm::dmat4 getPortWorldTransform(const GUID& nodeId, const GUID& portId, const std::vector<double>& parameters) const;

        nlohmann::json toJson() const;
        void           fromJson(const nlohmann::json& json, const PortFactory& portFactory);

      private:
        bool   isAncestor(const GUID& potentialAncestorId, const GUID& nodeId) const;
        size_t getConnectionCount(const GUID& nodeId, const GUID& portId, ConnectionMode mode) const;

        std::shared_ptr<SceneNode>                   rootNode;
        std::vector<std::shared_ptr<SceneNode>>      nodes;
        std::vector<std::shared_ptr<PortConnection>> connections;
    };
}
