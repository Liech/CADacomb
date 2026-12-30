#include "SceneGraph.h"

#include "CADacomb/Scene/Asset/Asset.h"
#include "CADacomb/Scene/Asset/AssetRegistry.h"
#include "CADacomb/Scene/SceneGraph/ConnectionMode.h"
#include "CADacomb/Scene/SceneGraph/Port/Port.h"
#include "CADacomb/Scene/SceneGraph/Port/Roadblock.h"
#include "CADacomb/Scene/SceneGraph/PortConnection.h"

#include <algorithm>
#include <cassert>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace CADacomb::SceneGraph
{
    SceneGraph::SceneGraph()
      : assets(std::make_unique<Scene::AssetRegistry>())
    {
    }

    SceneGraph::~SceneGraph() {}

    Scene::AssetRegistry& SceneGraph::getAssets()
    {
        return *assets;
    }

    const Scene::AssetRegistry& SceneGraph::getAssets() const
    {
        return *assets;
    }

    std::vector<GUID> SceneGraph::getAssets(const GUID& rootId, bool stopOnRoadblocks) const
    {
        std::vector<GUID> result;
        if (!assets->hasAsset(rootId))
        {
            return result;
        }

        std::unordered_set<std::string> visited;
        visited.insert(rootId.toString());

        std::vector<GUID> queue;
        queue.push_back(rootId);

        for (size_t i = 0; i < queue.size(); i++)
        {
            const GUID currentId = queue[i];
            for (const std::shared_ptr<PortConnection>& connection : connections)
            {
                if (connection->getMode() != ConnectionMode::Attach || connection->getParentNodeId() != currentId)
                {
                    continue;
                }

                if (stopOnRoadblocks && currentId != rootId)
                {
                    std::shared_ptr<const Port> parentPort      = findPort(connection->getParentNodeId(), connection->getParentPortId());
                    std::shared_ptr<const Port> childPort       = findPort(connection->getChildNodeId(), connection->getChildPortId());
                    const auto*                 parentRoadblock = dynamic_cast<const Roadblock*>(parentPort.get());
                    const auto*                 childRoadblock  = dynamic_cast<const Roadblock*>(childPort.get());
                    if ((parentRoadblock != nullptr && parentRoadblock->isRoadblock()) || (childRoadblock != nullptr && childRoadblock->isRoadblock()))
                    {
                        continue;
                    }
                }

                const GUID& childId = connection->getChildNodeId();
                if (visited.insert(childId.toString()).second)
                {
                    result.push_back(childId);
                    queue.push_back(childId);
                }
            }
        }

        return result;
    }

    GUID SceneGraph::getPortOwner(const GUID& portId) const
    {
        for (const std::shared_ptr<Scene::Asset>& asset : assets->getAssets())
        {
            if (!asset->getPort(portId).expired())
            {
                return asset->getId();
            }
        }
        return GUID();
    }

    bool SceneGraph::canConnect(const PortConnection& connection) const
    {
        const GUID& parentNodeId = connection.getParentNodeId();
        const GUID& parentPortId = connection.getParentPortId();
        const GUID& childNodeId  = connection.getChildNodeId();
        const GUID& childPortId  = connection.getChildPortId();

        if (parentNodeId == childNodeId)
        {
            return false;
        }

        std::shared_ptr<const Port> parentPort = findPort(parentNodeId, parentPortId);
        std::shared_ptr<const Port> childPort  = findPort(childNodeId, childPortId);
        if (parentPort == nullptr || childPort == nullptr)
        {
            return false;
        }

        if (!parentPort->isCompatibleWith(*childPort) || !childPort->isCompatibleWith(*parentPort))
        {
            return false;
        }

        if (connection.getParentParameters().size() != parentPort->getDimensionCount() || connection.getChildParameters().size() != childPort->getDimensionCount())
        {
            return false;
        }

        if (getConnections(parentNodeId, parentPortId).size() >= parentPort->getMaxConnections())
        {
            return false;
        }

        if (getConnections(childNodeId, childPortId).size() >= childPort->getMaxConnections())
        {
            return false;
        }

        ConnectionMode mode = connection.getMode();
        if (mode == ConnectionMode::Attach)
        {
            if (getConnectionCount(parentNodeId, parentPortId, ConnectionMode::Attach) >= parentPort->getMaxAttachments())
            {
                return false;
            }

            if (getConnectionCount(childNodeId, childPortId, ConnectionMode::Attach) >= childPort->getMaxAttachments())
            {
                return false;
            }

            if (!getParentAttachment(childNodeId).expired())
            {
                return false;
            }

            if (isAncestor(childNodeId, parentNodeId))
            {
                return false;
            }

            return true;
        }

        if (getConnectionCount(parentNodeId, parentPortId, ConnectionMode::Link) >= parentPort->getMaxLinks())
        {
            return false;
        }

        if (getConnectionCount(childNodeId, childPortId, ConnectionMode::Link) >= childPort->getMaxLinks())
        {
            return false;
        }

        return true;
    }

    bool SceneGraph::connect(const PortConnection& connection)
    {
        if (!canConnect(connection))
        {
            return false;
        }

        connections.push_back(std::make_shared<PortConnection>(connection));
        topologyRevision++;
        if (connection.getMode() == ConnectionMode::Attach)
        {
            transformRevision++;
        }
        return true;
    }

    bool SceneGraph::disconnect(const GUID& connectionId)
    {
        return removeConnectionsWhere([&connectionId](const PortConnection& connection) { return connection.getId() == connectionId; }) > 0;
    }

    size_t SceneGraph::disconnectPort(const GUID& ownerId, const GUID& portId)
    {
        return removeConnectionsWhere(
          [&ownerId, &portId](const PortConnection& connection)
          { return (connection.getParentNodeId() == ownerId && connection.getParentPortId() == portId) || (connection.getChildNodeId() == ownerId && connection.getChildPortId() == portId); });
    }

    size_t SceneGraph::disconnectOwner(const GUID& ownerId)
    {
        return removeConnectionsWhere([&ownerId](const PortConnection& connection) { return connection.getParentNodeId() == ownerId || connection.getChildNodeId() == ownerId; });
    }

    void SceneGraph::clear()
    {
        if (!connections.empty())
        {
            connections.clear();
            topologyRevision++;
            transformRevision++;
        }
    }

    bool SceneGraph::updateConnectionParameters(const GUID& connectionId, const std::vector<double>& parentParameters, const std::vector<double>& childParameters)
    {
        std::shared_ptr<PortConnection> connection = getConnection(connectionId).lock();
        if (connection == nullptr)
        {
            return false;
        }

        std::shared_ptr<const Port> parentPort = findPort(connection->getParentNodeId(), connection->getParentPortId());
        std::shared_ptr<const Port> childPort  = findPort(connection->getChildNodeId(), connection->getChildPortId());
        if (parentPort == nullptr || childPort == nullptr)
        {
            return false;
        }

        if (parentParameters.size() != parentPort->getDimensionCount() || childParameters.size() != childPort->getDimensionCount())
        {
            return false;
        }

        connection->setParentParameters(parentParameters);
        connection->setChildParameters(childParameters);
        transformRevision++;
        return true;
    }

    bool SceneGraph::updateConnectionLocalOffset(const GUID& connectionId, const glm::dmat4& localOffset)
    {
        std::shared_ptr<PortConnection> connection = getConnection(connectionId).lock();
        if (connection == nullptr)
        {
            return false;
        }

        connection->setLocalOffset(localOffset);
        transformRevision++;
        return true;
    }

    bool SceneGraph::isAncestor(const GUID& potentialAncestorId, const GUID& nodeId) const
    {
        GUID                                  currentId        = nodeId;
        std::shared_ptr<const PortConnection> parentAttachment = getParentAttachment(currentId).lock();
        while (parentAttachment != nullptr)
        {
            if (parentAttachment->getParentNodeId() == potentialAncestorId)
            {
                return true;
            }
            currentId        = parentAttachment->getParentNodeId();
            parentAttachment = getParentAttachment(currentId).lock();
        }
        return false;
    }

    size_t SceneGraph::getConnectionCount(const GUID& ownerId, const GUID& portId, ConnectionMode mode) const
    {
        size_t count = 0;
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if (connection->getMode() != mode)
            {
                continue;
            }
            if ((connection->getParentNodeId() == ownerId && connection->getParentPortId() == portId) || (connection->getChildNodeId() == ownerId && connection->getChildPortId() == portId))
            {
                count++;
            }
        }
        return count;
    }

    std::weak_ptr<PortConnection> SceneGraph::getConnection(const GUID& connectionId)
    {
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if (connection->getId() == connectionId)
            {
                return connection;
            }
        }
        return std::weak_ptr<PortConnection>();
    }

    std::weak_ptr<const PortConnection> SceneGraph::getConnection(const GUID& connectionId) const
    {
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if (connection->getId() == connectionId)
            {
                return connection;
            }
        }
        return std::weak_ptr<const PortConnection>();
    }

    const std::vector<std::shared_ptr<PortConnection>>& SceneGraph::getConnections() const
    {
        return connections;
    }

    std::weak_ptr<const PortConnection> SceneGraph::getParentAttachment(const GUID& childId) const
    {
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if (connection->getMode() == ConnectionMode::Attach && connection->getChildNodeId() == childId)
            {
                return connection;
            }
        }
        return std::weak_ptr<const PortConnection>();
    }

    std::vector<std::weak_ptr<const PortConnection>> SceneGraph::getChildAttachments(const GUID& parentId) const
    {
        std::vector<std::weak_ptr<const PortConnection>> result;
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if (connection->getMode() == ConnectionMode::Attach && connection->getParentNodeId() == parentId)
            {
                result.push_back(connection);
            }
        }
        return result;
    }

    std::vector<std::weak_ptr<const PortConnection>> SceneGraph::getConnections(const GUID& ownerId) const
    {
        std::vector<std::weak_ptr<const PortConnection>> result;
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if (connection->getParentNodeId() == ownerId || connection->getChildNodeId() == ownerId)
            {
                result.push_back(connection);
            }
        }
        return result;
    }

    std::vector<std::weak_ptr<const PortConnection>> SceneGraph::getConnections(const GUID& ownerId, const GUID& portId) const
    {
        std::vector<std::weak_ptr<const PortConnection>> result;
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if ((connection->getParentNodeId() == ownerId && connection->getParentPortId() == portId) || (connection->getChildNodeId() == ownerId && connection->getChildPortId() == portId))
            {
                result.push_back(connection);
            }
        }
        return result;
    }

    glm::dmat4 SceneGraph::getWorldTransform(const GUID& ownerId) const
    {
        if (!assets->hasAsset(ownerId))
        {
            throw std::out_of_range("Asset not found in AssetRegistry");
        }

        std::shared_ptr<const PortConnection> parentAttachment = getParentAttachment(ownerId).lock();
        if (parentAttachment == nullptr)
        {
            return glm::dmat4(1.0);
        }

        std::shared_ptr<const Port> parentPort = findPort(parentAttachment->getParentNodeId(), parentAttachment->getParentPortId());
        std::shared_ptr<const Port> childPort  = findPort(ownerId, parentAttachment->getChildPortId());
        if (parentPort == nullptr || childPort == nullptr)
        {
            return glm::dmat4(1.0);
        }

        glm::dmat4 parentWorld      = getWorldTransform(parentAttachment->getParentNodeId());
        glm::dmat4 parentPortMatrix = parentPort->portToMatrix(parentAttachment->getParentParameters());
        glm::dmat4 childPortMatrix  = childPort->portToMatrix(parentAttachment->getChildParameters());

        return parentWorld * parentPortMatrix * glm::inverse(childPortMatrix) * parentAttachment->getLocalOffset();
    }

    glm::dmat4 SceneGraph::getPortWorldTransform(const GUID& ownerId, const GUID& portId, const std::vector<double>& parameters) const
    {
        std::shared_ptr<const Port> port = findPort(ownerId, portId);
        if (port == nullptr)
        {
            throw std::out_of_range("Port not found for owner in AssetRegistry");
        }

        return getWorldTransform(ownerId) * port->portToMatrix(parameters);
    }

    size_t SceneGraph::getTopologyRevision() const
    {
        return topologyRevision;
    }

    size_t SceneGraph::getTransformRevision() const
    {
        return transformRevision;
    }

    nlohmann::json SceneGraph::toJson() const
    {
        nlohmann::json json;
        json["Version"] = 1;

        nlohmann::json connectionsJson = nlohmann::json::array();
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            connectionsJson.push_back(connection->toJson());
        }
        json["Connections"] = connectionsJson;

        return json;
    }

    void SceneGraph::fromJson(const nlohmann::json& json)
    {
        assert(json.at("Version").get<int>() == 1);

        connections.clear();
        for (const nlohmann::json& connectionJson : json.at("Connections"))
        {
            PortConnection loadedConnection = PortConnection::fromJson(connectionJson);
            bool           connected        = connect(loadedConnection);
            assert(connected);
        }
        topologyRevision++;
        transformRevision++;
    }

    std::shared_ptr<const Port> SceneGraph::findPort(const GUID& ownerId, const GUID& portId) const
    {
        std::shared_ptr<const Scene::Asset> asset = assets->getAsset(ownerId).lock();
        if (asset == nullptr)
        {
            return nullptr;
        }

        return asset->getPort(portId).lock();
    }

    size_t SceneGraph::removeConnectionsWhere(const std::function<bool(const PortConnection&)>& predicate)
    {
        bool   removedAttach = false;
        size_t removedCount  = std::erase_if(connections,
                                             [&predicate, &removedAttach](const std::shared_ptr<PortConnection>& connection)
                                             {
                                                if (!predicate(*connection))
                                                {
                                                    return false;
                                                }
                                                removedAttach = removedAttach || (connection->getMode() == ConnectionMode::Attach);
                                                return true;
                                             });
        if (removedCount > 0)
        {
            topologyRevision++;
            transformRevision += removedAttach ? 1 : 0;
        }
        return removedCount;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Scene/Asset/RootAsset.h"
#include "CADacomb/Scene/SceneGraph/Port/BasePort.h"
#include "CADacomb/Scene/SceneGraph/Port/FixedPort.h"
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <limits>

class GraphTestAsset : public CADacomb::Scene::Asset
{
  public:
    GraphTestAsset();
    virtual ~GraphTestAsset();

    std::string getType() const override;
};

GraphTestAsset::GraphTestAsset() {}

GraphTestAsset::~GraphTestAsset() {}

std::string GraphTestAsset::getType() const
{
    return "GraphTest";
}

class GraphMockFixedPort final
  : public CADacomb::SceneGraph::Port
  , public CADacomb::SceneGraph::Roadblock
{
  public:
    GraphMockFixedPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& localTransform, bool roadblock = false);
    virtual ~GraphMockFixedPort();

    std::string                      getClassName() const override;
    std::string                      getType() const override;
    size_t                           getDimensionCount() const override;
    CADacomb::SceneGraph::PortGender getGender() const override;
    size_t                           getMaxAttachments() const override;
    size_t                           getMaxLinks() const override;
    bool                             isRoadblock() const override;
    glm::dmat4                       portToMatrix(const std::vector<double>& parameters) const override;

  private:
    std::string                      type;
    CADacomb::SceneGraph::PortGender gender;
    size_t                           maxAttachments;
    size_t                           maxLinks;
    glm::dmat4                       localTransform;
    bool                             roadblock;
};

GraphMockFixedPort::GraphMockFixedPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& localTransform, bool roadblock)
  : type(type)
  , gender(gender)
  , maxAttachments(maxAttachments)
  , maxLinks(maxLinks)
  , localTransform(localTransform)
  , roadblock(roadblock)
{
}

GraphMockFixedPort::~GraphMockFixedPort() {}

std::string GraphMockFixedPort::getClassName() const
{
    return "GraphMockFixedPort";
}

std::string GraphMockFixedPort::getType() const
{
    return type;
}

size_t GraphMockFixedPort::getDimensionCount() const
{
    return 0;
}

CADacomb::SceneGraph::PortGender GraphMockFixedPort::getGender() const
{
    return gender;
}

size_t GraphMockFixedPort::getMaxAttachments() const
{
    return maxAttachments;
}

size_t GraphMockFixedPort::getMaxLinks() const
{
    return maxLinks;
}

bool GraphMockFixedPort::isRoadblock() const
{
    return roadblock;
}

glm::dmat4 GraphMockFixedPort::portToMatrix(const std::vector<double>&) const
{
    return localTransform;
}

class GraphMockAxisPort : public CADacomb::SceneGraph::Port
{
  public:
    GraphMockAxisPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& baseTransform);
    virtual ~GraphMockAxisPort();

    std::string                      getClassName() const override;
    std::string                      getType() const override;
    size_t                           getDimensionCount() const override;
    CADacomb::SceneGraph::PortGender getGender() const override;
    size_t                           getMaxAttachments() const override;
    size_t                           getMaxLinks() const override;
    glm::dmat4                       portToMatrix(const std::vector<double>& parameters) const override;

  private:
    std::string                      type;
    CADacomb::SceneGraph::PortGender gender;
    size_t                           maxAttachments;
    size_t                           maxLinks;
    glm::dmat4                       baseTransform;
};

GraphMockAxisPort::GraphMockAxisPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& baseTransform)
  : type(type)
  , gender(gender)
  , maxAttachments(maxAttachments)
  , maxLinks(maxLinks)
  , baseTransform(baseTransform)
{
}

GraphMockAxisPort::~GraphMockAxisPort() {}

std::string GraphMockAxisPort::getClassName() const
{
    return "GraphMockAxisPort";
}

std::string GraphMockAxisPort::getType() const
{
    return type;
}

size_t GraphMockAxisPort::getDimensionCount() const
{
    return 2;
}

CADacomb::SceneGraph::PortGender GraphMockAxisPort::getGender() const
{
    return gender;
}

size_t GraphMockAxisPort::getMaxAttachments() const
{
    return maxAttachments;
}

size_t GraphMockAxisPort::getMaxLinks() const
{
    return maxLinks;
}

glm::dmat4 GraphMockAxisPort::portToMatrix(const std::vector<double>& parameters) const
{
    glm::dmat4 offset   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 0.0, parameters[0]));
    glm::dmat4 rotation = glm::rotate(glm::dmat4(1.0), parameters[1], glm::dvec3(0.0, 0.0, 1.0));
    return baseTransform * offset * rotation;
}

TEST_CASE("SceneGraph/WorldTransformParametricChainAndLivePortUpdates")
{
    auto                            graph    = std::make_shared<CADacomb::SceneGraph::SceneGraph>();
    CADacomb::Scene::AssetRegistry& registry = graph->getAssets();

    auto root = std::make_shared<GraphTestAsset>();
    auto rail = std::make_shared<GraphMockAxisPort>(
      "GuideRail", CADacomb::SceneGraph::PortGender::Neutral, std::numeric_limits<size_t>::max(), std::numeric_limits<size_t>::max(), glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 2.0, 0.0)));
    root->addPort(rail);
    root->setSceneGraph(graph);
    registry.addAsset(root);

    auto child        = std::make_shared<GraphTestAsset>();
    auto childAdapter = std::make_shared<GraphMockFixedPort>("GuideRail",
                                                             CADacomb::SceneGraph::PortGender::Neutral,
                                                             1,
                                                             1,
                                                             glm::translate(glm::dmat4(1.0), glm::dvec3(3.0, 0.0, 0.0)) * glm::rotate(glm::dmat4(1.0), glm::radians(45.0), glm::dvec3(0.0, 1.0, 0.0)));
    auto childSocket  = std::make_shared<CADacomb::SceneGraph::FixedPort>();
    childSocket->setTransformation(glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 5.0, 0.0)));
    child->addPort(childAdapter);
    child->addPort(childSocket);
    child->setSceneGraph(graph);
    registry.addAsset(child);

    auto grandChild = std::make_shared<GraphTestAsset>();
    grandChild->addPort(std::make_shared<CADacomb::SceneGraph::OriginPort>());
    grandChild->setSceneGraph(graph);
    registry.addAsset(grandChild);

    CADacomb::SceneGraph::PortConnection conn1;
    conn1.setParentNodeId(root->getId());
    conn1.setParentPortId(rail->getId());
    conn1.setParentParameters({ 4.0, glm::radians(30.0) });
    conn1.setChildNodeId(child->getId());
    conn1.setChildPortId(childAdapter->getId());
    REQUIRE(graph->connect(conn1));

    CADacomb::SceneGraph::PortConnection conn2;
    conn2.setParentNodeId(child->getId());
    conn2.setParentPortId(childSocket->getId());
    conn2.setChildNodeId(grandChild->getId());
    conn2.setChildPortId(grandChild->getPorts()[0]->getId());
    REQUIRE(graph->connect(conn2));

    CHECK(root->getWorldTransform() == glm::dmat4(1.0));
    glm::dmat4 expectedParentPortWorld = root->getWorldTransform() * rail->portToMatrix({ 4.0, glm::radians(30.0) });
    glm::dmat4 actualChildPortWorld    = child->getWorldTransform() * childAdapter->portToMatrix({});
    for (int col = 0; col < 4; col++)
    {
        for (int row = 0; row < 4; row++)
        {
            CHECK(actualChildPortWorld[col][row] == Catch::Approx(expectedParentPortWorld[col][row]).margin(1e-12));
        }
    }

    glm::dmat4 movedSocket = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 12.0, 0.0));
    childSocket->setTransformation(movedSocket);
    CHECK(grandChild->getWorldTransform() == child->getWorldTransform() * movedSocket);
    CHECK(graph->getPortWorldTransform(child->getId(), childSocket->getId(), {}) == child->getWorldTransform() * movedSocket);

    // Safe fallback if a port is removed from an Asset without disconnecting first
    CHECK(child->removePort(childSocket->getId()));
    CHECK(grandChild->getWorldTransform() == glm::dmat4(1.0));
    CHECK(graph->disconnectPort(child->getId(), childSocket->getId()) == 1);
}

TEST_CASE("SceneGraph/ValidationCapacityCyclesAndLinks")
{
    auto                            graph    = std::make_shared<CADacomb::SceneGraph::SceneGraph>();
    CADacomb::Scene::AssetRegistry& registry = graph->getAssets();

    auto nodeA   = std::make_shared<GraphTestAsset>();
    auto nodeB   = std::make_shared<GraphTestAsset>();
    auto nodeC   = std::make_shared<GraphTestAsset>();
    auto pMale   = std::make_shared<GraphMockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Male, 1, 1, glm::dmat4(1.0));
    auto pFem    = std::make_shared<GraphMockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Female, 1, 1, glm::dmat4(1.0));
    auto pNeut   = std::make_shared<GraphMockFixedPort>("Peer", CADacomb::SceneGraph::PortGender::Neutral, 0, 2, glm::dmat4(1.0));
    auto bNeut   = std::make_shared<GraphMockFixedPort>("Peer", CADacomb::SceneGraph::PortGender::Neutral, 0, 2, glm::dmat4(1.0));
    auto bFem    = std::make_shared<GraphMockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Female, 1, 1, glm::dmat4(1.0));
    auto cMale   = std::make_shared<GraphMockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Male, 1, 1, glm::dmat4(1.0));
    auto cBase   = std::make_shared<CADacomb::SceneGraph::BasePort>();
    auto aOrigin = std::make_shared<CADacomb::SceneGraph::OriginPort>();
    nodeA->addPort(aOrigin);
    nodeA->addPort(pMale);
    nodeA->addPort(pFem);
    nodeA->addPort(pNeut);
    nodeB->addPort(bFem);
    nodeB->addPort(bNeut);
    nodeC->addPort(cMale);
    nodeC->addPort(cBase);
    registry.addAsset(nodeA);
    registry.addAsset(nodeB);
    registry.addAsset(nodeC);

    CADacomb::SceneGraph::PortConnection selfConn;
    selfConn.setParentNodeId(nodeA->getId());
    selfConn.setParentPortId(pMale->getId());
    selfConn.setChildNodeId(nodeA->getId());
    selfConn.setChildPortId(pFem->getId());
    CHECK_FALSE(graph->canConnect(selfConn));

    CADacomb::SceneGraph::PortConnection connAB;
    connAB.setParentNodeId(nodeA->getId());
    connAB.setParentPortId(pMale->getId());
    connAB.setChildNodeId(nodeB->getId());
    connAB.setChildPortId(bFem->getId());
    REQUIRE(graph->connect(connAB));

    // Capacity exceeded on pMale
    CADacomb::SceneGraph::PortConnection connAC;
    connAC.setParentNodeId(nodeA->getId());
    connAC.setParentPortId(pFem->getId());
    connAC.setChildNodeId(nodeC->getId());
    connAC.setChildPortId(cMale->getId());
    REQUIRE(graph->connect(connAC));

    // Cycle rejection via Base ports (C -> A while A -> C)
    CADacomb::SceneGraph::PortConnection cycle;
    cycle.setParentNodeId(nodeC->getId());
    cycle.setParentPortId(cBase->getId());
    cycle.setChildNodeId(nodeA->getId());
    cycle.setChildPortId(aOrigin->getId());
    CHECK_FALSE(graph->canConnect(cycle));

    // Link-only ports reject Attach but allow cyclic Links
    CADacomb::SceneGraph::PortConnection linkAttach;
    linkAttach.setParentNodeId(nodeA->getId());
    linkAttach.setParentPortId(pNeut->getId());
    linkAttach.setChildNodeId(nodeB->getId());
    linkAttach.setChildPortId(bNeut->getId());
    CHECK_FALSE(graph->connect(linkAttach));

    linkAttach.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    REQUIRE(graph->connect(linkAttach));

    CADacomb::SceneGraph::PortConnection linkBack;
    linkBack.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    linkBack.setParentNodeId(nodeB->getId());
    linkBack.setParentPortId(bNeut->getId());
    linkBack.setChildNodeId(nodeA->getId());
    linkBack.setChildPortId(pNeut->getId());
    REQUIRE(graph->connect(linkBack));
}

TEST_CASE("SceneGraph/QueriesDisconnectAndJsonRoundTrip")
{
    auto                            graph    = std::make_shared<CADacomb::SceneGraph::SceneGraph>();
    CADacomb::Scene::AssetRegistry& registry = graph->getAssets();

    auto root  = std::make_shared<CADacomb::Scene::RootAsset>();
    auto child = std::make_shared<GraphTestAsset>();
    child->addPort(std::make_shared<CADacomb::SceneGraph::OriginPort>());
    root->setSceneGraph(graph);
    child->setSceneGraph(graph);
    registry.addAsset(root);
    registry.addAsset(child);

    glm::dmat4                           offset = glm::translate(glm::dmat4(1.0), glm::dvec3(4.0, 5.0, 6.0));
    CADacomb::SceneGraph::PortConnection conn;
    conn.setParentNodeId(root->getId());
    conn.setParentPortId(root->getPorts()[0]->getId());
    conn.setLocalOffset(offset);
    conn.setChildNodeId(child->getId());
    conn.setChildPortId(child->getPorts()[0]->getId());
    REQUIRE(graph->connect(conn));

    CHECK(graph->getPortOwner(root->getPorts()[0]->getId()) == root->getId());
    CHECK(graph->getPortOwner(CADacomb::GUID::random()).isEmpty());
    CHECK(child->getWorldTransform() == offset);

    glm::dmat4 updatedOffset = glm::translate(glm::dmat4(1.0), glm::dvec3(9.0, 8.0, 7.0));
    CHECK(graph->updateConnectionLocalOffset(conn.getId(), updatedOffset));
    CHECK(child->getWorldTransform() == updatedOffset);

    nlohmann::json                   json = graph->toJson();
    CADacomb::SceneGraph::SceneGraph loaded;
    loaded.getAssets().addAsset(root);
    loaded.getAssets().addAsset(child);
    loaded.fromJson(json);
    CHECK(json.at("Version").get<int>() == 1);
    CHECK(loaded.getConnections().size() == 1);
    CHECK(loaded.getWorldTransform(child->getId()) == updatedOffset);

    CHECK(loaded.disconnectOwner(child->getId()) == 1);
    CHECK(loaded.getConnections().empty());
}

TEST_CASE("SceneGraph/GetAssetsStopsOnRoadblocks")
{
    auto                            graph    = std::make_shared<CADacomb::SceneGraph::SceneGraph>();
    CADacomb::Scene::AssetRegistry& registry = graph->getAssets();

    auto makeAsset = [&registry, &graph]()
    {
        auto asset = std::make_shared<GraphTestAsset>();
        asset->addPort(std::make_shared<CADacomb::SceneGraph::OriginPort>());
        asset->addPort(std::make_shared<CADacomb::SceneGraph::BasePort>());
        asset->setSceneGraph(graph);
        registry.addAsset(asset);
        return asset;
    };

    auto root = std::make_shared<CADacomb::Scene::RootAsset>();
    root->setSceneGraph(graph);
    registry.addAsset(root);

    auto normalChild     = makeAsset();
    auto baker           = makeAsset();
    auto visibleChild    = makeAsset();
    auto hiddenChild     = makeAsset();
    auto nestedBaker     = makeAsset();
    auto deepHiddenChild = makeAsset();

    auto bakeInputPort = std::make_shared<GraphMockFixedPort>("Base", CADacomb::SceneGraph::PortGender::Female, 10, 0, glm::dmat4(1.0), true);
    baker->addPort(bakeInputPort);

    auto nestedBakeInputPort = std::make_shared<GraphMockFixedPort>("Base", CADacomb::SceneGraph::PortGender::Female, 10, 0, glm::dmat4(1.0), true);
    nestedBaker->addPort(nestedBakeInputPort);

    auto attach = [&graph](const CADacomb::GUID& parentId, const CADacomb::GUID& parentPortId, const CADacomb::GUID& childId, const CADacomb::GUID& childPortId)
    {
        CADacomb::SceneGraph::PortConnection conn;
        conn.setParentNodeId(parentId);
        conn.setParentPortId(parentPortId);
        conn.setChildNodeId(childId);
        conn.setChildPortId(childPortId);
        REQUIRE(graph->connect(conn));
    };

    attach(root->getId(), root->getPorts()[0]->getId(), normalChild->getId(), normalChild->getPorts()[0]->getId());
    attach(root->getId(), root->getPorts()[0]->getId(), baker->getId(), baker->getPorts()[0]->getId());
    attach(baker->getId(), baker->getPorts()[1]->getId(), visibleChild->getId(), visibleChild->getPorts()[0]->getId());
    attach(baker->getId(), bakeInputPort->getId(), hiddenChild->getId(), hiddenChild->getPorts()[0]->getId());
    attach(hiddenChild->getId(), hiddenChild->getPorts()[1]->getId(), nestedBaker->getId(), nestedBaker->getPorts()[0]->getId());
    attach(nestedBaker->getId(), nestedBakeInputPort->getId(), deepHiddenChild->getId(), deepHiddenChild->getPorts()[0]->getId());

    std::vector<CADacomb::GUID> stoppedFromRoot = graph->getAssets(root->getId(), true);
    CHECK(stoppedFromRoot.size() == 3);
    CHECK(std::find(stoppedFromRoot.begin(), stoppedFromRoot.end(), root->getId()) == stoppedFromRoot.end());
    CHECK(std::find(stoppedFromRoot.begin(), stoppedFromRoot.end(), normalChild->getId()) != stoppedFromRoot.end());
    CHECK(std::find(stoppedFromRoot.begin(), stoppedFromRoot.end(), baker->getId()) != stoppedFromRoot.end());
    CHECK(std::find(stoppedFromRoot.begin(), stoppedFromRoot.end(), visibleChild->getId()) != stoppedFromRoot.end());

    std::vector<CADacomb::GUID> allFromRoot = graph->getAssets(root->getId(), false);
    CHECK(allFromRoot.size() == 6);
    CHECK(std::find(allFromRoot.begin(), allFromRoot.end(), root->getId()) == allFromRoot.end());

    std::vector<CADacomb::GUID> stoppedFromBaker = graph->getAssets(baker->getId(), true);
    CHECK(stoppedFromBaker.size() == 3);
    CHECK(std::find(stoppedFromBaker.begin(), stoppedFromBaker.end(), baker->getId()) == stoppedFromBaker.end());
    CHECK(std::find(stoppedFromBaker.begin(), stoppedFromBaker.end(), visibleChild->getId()) != stoppedFromBaker.end());
    CHECK(std::find(stoppedFromBaker.begin(), stoppedFromBaker.end(), hiddenChild->getId()) != stoppedFromBaker.end());
    CHECK(std::find(stoppedFromBaker.begin(), stoppedFromBaker.end(), nestedBaker->getId()) != stoppedFromBaker.end());

    std::vector<CADacomb::GUID> allFromBaker = graph->getAssets(baker->getId(), false);
    CHECK(allFromBaker.size() == 4);
    CHECK(std::find(allFromBaker.begin(), allFromBaker.end(), deepHiddenChild->getId()) != allFromBaker.end());

    CHECK(graph->getAssets(CADacomb::GUID::random(), true).empty());
    CHECK(graph->getAssets(bakeInputPort->getId(), true).empty());
}

TEST_CASE("SceneGraph/TopologyAndTransformRevisions")
{
    auto                            graph    = std::make_shared<CADacomb::SceneGraph::SceneGraph>();
    CADacomb::Scene::AssetRegistry& registry = graph->getAssets();

    CHECK(graph->getTopologyRevision() == 0);
    CHECK(graph->getTransformRevision() == 0);

    auto parent    = std::make_shared<GraphTestAsset>();
    auto child     = std::make_shared<GraphTestAsset>();
    auto rail      = std::make_shared<GraphMockAxisPort>("GuideRail", CADacomb::SceneGraph::PortGender::Neutral, 1, 1, glm::dmat4(1.0));
    auto linkA     = std::make_shared<GraphMockFixedPort>("Peer", CADacomb::SceneGraph::PortGender::Neutral, 0, 2, glm::dmat4(1.0));
    auto linkB     = std::make_shared<GraphMockFixedPort>("Peer", CADacomb::SceneGraph::PortGender::Neutral, 0, 2, glm::dmat4(1.0));
    auto childRail = std::make_shared<GraphMockFixedPort>("GuideRail", CADacomb::SceneGraph::PortGender::Neutral, 1, 1, glm::dmat4(1.0));
    parent->addPort(rail);
    parent->addPort(linkA);
    child->addPort(childRail);
    child->addPort(linkB);
    registry.addAsset(parent);
    registry.addAsset(child);

    CADacomb::SceneGraph::PortConnection linkConn;
    linkConn.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    linkConn.setParentNodeId(parent->getId());
    linkConn.setParentPortId(linkA->getId());
    linkConn.setChildNodeId(child->getId());
    linkConn.setChildPortId(linkB->getId());
    REQUIRE(graph->connect(linkConn));
    CHECK(graph->getTopologyRevision() == 1);
    CHECK(graph->getTransformRevision() == 0);

    CADacomb::SceneGraph::PortConnection attachConn;
    attachConn.setMode(CADacomb::SceneGraph::ConnectionMode::Attach);
    attachConn.setParentNodeId(parent->getId());
    attachConn.setParentPortId(rail->getId());
    attachConn.setParentParameters({ 1.0, 0.0 });
    attachConn.setChildNodeId(child->getId());
    attachConn.setChildPortId(childRail->getId());
    REQUIRE(graph->connect(attachConn));
    CHECK(graph->getTopologyRevision() == 2);
    CHECK(graph->getTransformRevision() == 1);

    REQUIRE(graph->updateConnectionLocalOffset(attachConn.getId(), glm::translate(glm::dmat4(1.0), glm::dvec3(2.0, 0.0, 0.0))));
    CHECK(graph->getTopologyRevision() == 2);
    CHECK(graph->getTransformRevision() == 2);

    REQUIRE(graph->updateConnectionParameters(attachConn.getId(), { 3.0, 0.5 }, {}));
    CHECK(graph->getTopologyRevision() == 2);
    CHECK(graph->getTransformRevision() == 3);

    REQUIRE(graph->disconnect(linkConn.getId()));
    CHECK(graph->getTopologyRevision() == 3);
    CHECK(graph->getTransformRevision() == 3);

    REQUIRE(graph->disconnect(attachConn.getId()));
    CHECK(graph->getTopologyRevision() == 4);
    CHECK(graph->getTransformRevision() == 4);
}
#endif
