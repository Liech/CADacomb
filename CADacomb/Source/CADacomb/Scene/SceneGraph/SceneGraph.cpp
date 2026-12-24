#include "SceneGraph.h"

#include "CADacomb/Scene/SceneGraph/Port/BasePort.h"
#include "CADacomb/Scene/SceneGraph/Port/PortFactory.h"
#include "CADacomb/Scene/SceneGraph/PortConnection.h"
#include "CADacomb/Scene/SceneGraph/SceneGraphSerialization.h"
#include "CADacomb/Scene/SceneGraph/SceneGraphValidation.h"
#include "CADacomb/Scene/SceneGraph/SceneNode.h"

#include <algorithm>
#include <cassert>
#include <stdexcept>

namespace CADacomb::SceneGraph
{
    SceneGraph::SceneGraph()
    {
        rootNode = std::make_shared<SceneNode>();
        rootNode->addPort(std::make_unique<BasePort>());
        nodes.push_back(rootNode);
    }

    SceneGraph::~SceneGraph() {}

    void SceneGraph::addNode(std::unique_ptr<SceneNode> node)
    {
        nodes.push_back(std::shared_ptr<SceneNode>(std::move(node)));
    }

    bool SceneGraph::removeNode(const GUID& nodeId)
    {
        if (nodeId == rootNode->getId())
        {
            return false;
        }

        std::erase_if(connections, [&nodeId](const std::shared_ptr<PortConnection>& connection) { return connection->getParentNodeId() == nodeId || connection->getChildNodeId() == nodeId; });

        size_t removedCount = std::erase_if(nodes, [&nodeId](const std::shared_ptr<SceneNode>& node) { return node->getId() == nodeId; });
        return removedCount > 0;
    }

    std::weak_ptr<SceneNode> SceneGraph::getRootNode()
    {
        return rootNode;
    }

    std::weak_ptr<const SceneNode> SceneGraph::getRootNode() const
    {
        return rootNode;
    }

    std::weak_ptr<SceneNode> SceneGraph::getNode(const GUID& nodeId)
    {
        for (const std::shared_ptr<SceneNode>& node : nodes)
        {
            if (node->getId() == nodeId)
            {
                return node;
            }
        }
        return std::weak_ptr<SceneNode>();
    }

    std::weak_ptr<const SceneNode> SceneGraph::getNode(const GUID& nodeId) const
    {
        for (const std::shared_ptr<SceneNode>& node : nodes)
        {
            if (node->getId() == nodeId)
            {
                return node;
            }
        }
        return std::weak_ptr<const SceneNode>();
    }

    std::weak_ptr<const SceneNode> SceneGraph::getPortOwner(const GUID& portId) const
    {
        for (const std::shared_ptr<SceneNode>& node : nodes)
        {
            if (!node->getPort(portId).expired())
            {
                return node;
            }
        }
        return std::weak_ptr<const SceneNode>();
    }

    const std::vector<std::shared_ptr<SceneNode>>& SceneGraph::getNodes() const
    {
        return nodes;
    }

    bool SceneGraph::canConnect(const PortConnection& connection) const
    {
        return SceneGraphValidation::canConnect(*this, connection);
    }

    bool SceneGraph::connect(const PortConnection& connection)
    {
        if (!canConnect(connection))
        {
            return false;
        }

        connections.push_back(std::make_shared<PortConnection>(connection));
        return true;
    }

    bool SceneGraph::disconnect(const GUID& connectionId)
    {
        size_t removedCount = std::erase_if(connections, [&connectionId](const std::shared_ptr<PortConnection>& connection) { return connection->getId() == connectionId; });
        return removedCount > 0;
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

    std::weak_ptr<const PortConnection> SceneGraph::getParentAttachment(const GUID& childNodeId) const
    {
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if (connection->getMode() == ConnectionMode::Attach && connection->getChildNodeId() == childNodeId)
            {
                return connection;
            }
        }
        return std::weak_ptr<const PortConnection>();
    }

    std::vector<std::weak_ptr<const PortConnection>> SceneGraph::getChildAttachments(const GUID& parentNodeId) const
    {
        std::vector<std::weak_ptr<const PortConnection>> result;
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if (connection->getMode() == ConnectionMode::Attach && connection->getParentNodeId() == parentNodeId)
            {
                result.push_back(connection);
            }
        }
        return result;
    }

    std::vector<std::weak_ptr<const PortConnection>> SceneGraph::getConnections(const GUID& nodeId) const
    {
        std::vector<std::weak_ptr<const PortConnection>> result;
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if (connection->getParentNodeId() == nodeId || connection->getChildNodeId() == nodeId)
            {
                result.push_back(connection);
            }
        }
        return result;
    }

    std::vector<std::weak_ptr<const PortConnection>> SceneGraph::getConnections(const GUID& nodeId, const GUID& portId) const
    {
        std::vector<std::weak_ptr<const PortConnection>> result;
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if ((connection->getParentNodeId() == nodeId && connection->getParentPortId() == portId) || (connection->getChildNodeId() == nodeId && connection->getChildPortId() == portId))
            {
                result.push_back(connection);
            }
        }
        return result;
    }

    glm::dmat4 SceneGraph::getWorldTransform(const GUID& nodeId) const
    {
        std::shared_ptr<const SceneNode> node = getNode(nodeId).lock();
        if (node == nullptr)
        {
            throw std::out_of_range("SceneNode not found in SceneGraph");
        }

        std::shared_ptr<const PortConnection> parentAttachment = getParentAttachment(nodeId).lock();
        if (parentAttachment == nullptr)
        {
            return glm::dmat4(1.0);
        }

        std::shared_ptr<const SceneNode> parentNode       = getNode(parentAttachment->getParentNodeId()).lock();
        std::shared_ptr<const Port>      parentPort       = parentNode->getPort(parentAttachment->getParentPortId()).lock();
        std::shared_ptr<const Port>      childPort        = node->getPort(parentAttachment->getChildPortId()).lock();
        glm::dmat4                       parentWorld      = getWorldTransform(parentNode->getId());
        glm::dmat4                       parentPortMatrix = parentPort->portToMatrix(parentAttachment->getParentParameters());
        glm::dmat4                       childPortMatrix  = childPort->portToMatrix(parentAttachment->getChildParameters());

        return parentWorld * parentPortMatrix * glm::inverse(childPortMatrix) * parentAttachment->getLocalOffset();
    }

    glm::dmat4 SceneGraph::getPortWorldTransform(const GUID& nodeId, const GUID& portId, const std::vector<double>& parameters) const
    {
        std::shared_ptr<const SceneNode> node = getNode(nodeId).lock();
        if (node == nullptr)
        {
            throw std::out_of_range("SceneNode not found in SceneGraph");
        }

        std::shared_ptr<const Port> port = node->getPort(portId).lock();
        if (port == nullptr)
        {
            throw std::out_of_range("Port not found on SceneNode");
        }

        return getWorldTransform(nodeId) * port->portToMatrix(parameters);
    }

    nlohmann::json SceneGraph::toJson() const
    {
        return SceneGraphSerialization::toJson(*this);
    }

    void SceneGraph::fromJson(const nlohmann::json& json, const PortFactory& portFactory)
    {
        std::shared_ptr<SceneNode>              loadedRootNode;
        std::vector<std::shared_ptr<SceneNode>> loadedNodes;
        std::vector<PortConnection>             loadedConnections;

        SceneGraphSerialization::fromJson(json, portFactory, loadedRootNode, loadedNodes, loadedConnections);

        nodes    = std::move(loadedNodes);
        rootNode = loadedRootNode;
        connections.clear();

        for (const PortConnection& loadedConnection : loadedConnections)
        {
            bool connected = connect(loadedConnection);
            assert(connected);
        }
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Scene/SceneGraph/Port/BasePort.h"
#include "CADacomb/Scene/SceneGraph/Port/FixedPort.h"
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"
#include "CADacomb/Scene/SceneGraph/SceneGraphSerialization.h"
#include "CADacomb/Scene/SceneGraph/SceneGraphValidation.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <limits>

class MockFixedPort : public CADacomb::SceneGraph::Port
{
  public:
    MockFixedPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& localTransform);
    virtual ~MockFixedPort();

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
    glm::dmat4                       localTransform;
};

MockFixedPort::MockFixedPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& localTransform)
  : type(type)
  , gender(gender)
  , maxAttachments(maxAttachments)
  , maxLinks(maxLinks)
  , localTransform(localTransform)
{
}

MockFixedPort::~MockFixedPort() {}

std::string MockFixedPort::getClassName() const
{
    return "MockFixedPort";
}

std::string MockFixedPort::getType() const
{
    return type;
}

size_t MockFixedPort::getDimensionCount() const
{
    return 0;
}

CADacomb::SceneGraph::PortGender MockFixedPort::getGender() const
{
    return gender;
}

size_t MockFixedPort::getMaxAttachments() const
{
    return maxAttachments;
}

size_t MockFixedPort::getMaxLinks() const
{
    return maxLinks;
}

glm::dmat4 MockFixedPort::portToMatrix(const std::vector<double>&) const
{
    return localTransform;
}

class MockAxisPort : public CADacomb::SceneGraph::Port
{
  public:
    MockAxisPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& baseTransform);
    virtual ~MockAxisPort();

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

MockAxisPort::MockAxisPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& baseTransform)
  : type(type)
  , gender(gender)
  , maxAttachments(maxAttachments)
  , maxLinks(maxLinks)
  , baseTransform(baseTransform)
{
}

MockAxisPort::~MockAxisPort() {}

std::string MockAxisPort::getClassName() const
{
    return "MockAxisPort";
}

std::string MockAxisPort::getType() const
{
    return type;
}

size_t MockAxisPort::getDimensionCount() const
{
    return 2;
}

CADacomb::SceneGraph::PortGender MockAxisPort::getGender() const
{
    return gender;
}

size_t MockAxisPort::getMaxAttachments() const
{
    return maxAttachments;
}

size_t MockAxisPort::getMaxLinks() const
{
    return maxLinks;
}

glm::dmat4 MockAxisPort::portToMatrix(const std::vector<double>& parameters) const
{
    glm::dmat4 offset   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 0.0, parameters[0]));
    glm::dmat4 rotation = glm::rotate(glm::dmat4(1.0), parameters[1], glm::dvec3(0.0, 0.0, 1.0));
    return baseTransform * offset * rotation;
}

TEST_CASE("SceneGraph/WorldTransformRootIdentityAndParametricChain")
{
    CADacomb::SceneGraph::SceneGraph graph;

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> root     = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   rootId   = root->getId();
    glm::dmat4                                       railBase = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 2.0, 0.0));
    std::unique_ptr<MockAxisPort>                    railPort =
      std::make_unique<MockAxisPort>("GuideRail", CADacomb::SceneGraph::PortGender::Neutral, std::numeric_limits<size_t>::max(), std::numeric_limits<size_t>::max(), railBase);
    CADacomb::GUID railPortId = railPort->getId();
    root->addPort(std::move(railPort));
    graph.addNode(std::move(root));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> child   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   childId = child->getId();
    glm::dmat4                     childAdapterLocal         = glm::translate(glm::dmat4(1.0), glm::dvec3(3.0, 0.0, 0.0)) * glm::rotate(glm::dmat4(1.0), glm::radians(45.0), glm::dvec3(0.0, 1.0, 0.0));
    std::unique_ptr<MockFixedPort> childAdapter              = std::make_unique<MockFixedPort>("GuideRail", CADacomb::SceneGraph::PortGender::Neutral, 1, 1, childAdapterLocal);
    glm::dmat4                     childSocketLocal          = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 5.0, 0.0));
    std::unique_ptr<MockFixedPort> childSocket               = std::make_unique<MockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Female, 1, 1, childSocketLocal);
    CADacomb::GUID                 childAdapterId            = childAdapter->getId();
    CADacomb::GUID                 childSocketId             = childSocket->getId();
    child->addPort(std::move(childAdapter));
    child->addPort(std::move(childSocket));
    graph.addNode(std::move(child));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> grandChild         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   grandChildId       = grandChild->getId();
    glm::dmat4                                       grandChildPinLocal = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 0.0, 1.0));
    std::unique_ptr<MockFixedPort>                   grandChildPin      = std::make_unique<MockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Male, 1, 1, grandChildPinLocal);
    CADacomb::GUID                                   grandChildPinId    = grandChildPin->getId();
    grandChild->addPort(std::move(grandChildPin));
    graph.addNode(std::move(grandChild));

    double                               railOffset   = 4.0;
    double                               railRotation = glm::radians(30.0);
    CADacomb::SceneGraph::PortConnection conn1;
    conn1.setParentNodeId(rootId);
    conn1.setParentPortId(railPortId);
    conn1.setParentParameters({ railOffset, railRotation });
    conn1.setChildNodeId(childId);
    conn1.setChildPortId(childAdapterId);
    REQUIRE(graph.connect(conn1));

    CADacomb::SceneGraph::PortConnection conn2;
    conn2.setParentNodeId(childId);
    conn2.setParentPortId(childSocketId);
    conn2.setChildNodeId(grandChildId);
    conn2.setChildPortId(grandChildPinId);
    REQUIRE(graph.connect(conn2));

    glm::dmat4 rootWorld       = graph.getWorldTransform(rootId);
    glm::dmat4 childWorld      = graph.getWorldTransform(childId);
    glm::dmat4 grandChildWorld = graph.getWorldTransform(grandChildId);

    CHECK(rootWorld == glm::dmat4(1.0));

    std::shared_ptr<const CADacomb::SceneGraph::Port> lockedRail         = graph.getNode(rootId).lock()->getPort(railPortId).lock();
    std::shared_ptr<const CADacomb::SceneGraph::Port> lockedChildAdapter = graph.getNode(childId).lock()->getPort(childAdapterId).lock();
    std::shared_ptr<const CADacomb::SceneGraph::Port> lockedChildSocket  = graph.getNode(childId).lock()->getPort(childSocketId).lock();
    std::shared_ptr<const CADacomb::SceneGraph::Port> lockedGrandPin     = graph.getNode(grandChildId).lock()->getPort(grandChildPinId).lock();

    glm::dmat4 expectedParentPortWorld = rootWorld * lockedRail->portToMatrix({ railOffset, railRotation });
    glm::dmat4 actualChildPortWorld    = childWorld * lockedChildAdapter->portToMatrix({});
    for (int col = 0; col < 4; col++)
    {
        for (int row = 0; row < 4; row++)
        {
            CHECK(actualChildPortWorld[col][row] == Catch::Approx(expectedParentPortWorld[col][row]).margin(1e-12));
        }
    }

    glm::dmat4 expectedChildSocketWorld = childWorld * lockedChildSocket->portToMatrix({});
    glm::dmat4 actualGrandChildPinWorld = grandChildWorld * lockedGrandPin->portToMatrix({});
    for (int col = 0; col < 4; col++)
    {
        for (int row = 0; row < 4; row++)
        {
            CHECK(actualGrandChildPinWorld[col][row] == Catch::Approx(expectedChildSocketWorld[col][row]).margin(1e-12));
        }
    }
}

TEST_CASE("SceneGraph/DisconnectAndRemoveNodeCleanup")
{
    CADacomb::SceneGraph::SceneGraph graph;

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> parent   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   parentId = parent->getId();
    std::unique_ptr<MockFixedPort>                   pPort    = std::make_unique<MockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Female, 1, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   pPortId  = pPort->getId();
    parent->addPort(std::move(pPort));
    graph.addNode(std::move(parent));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> child   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   childId = child->getId();
    glm::dmat4                                       offset  = glm::translate(glm::dmat4(1.0), glm::dvec3(5.0, 0.0, 0.0));
    std::unique_ptr<MockFixedPort>                   cPort   = std::make_unique<MockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Male, 1, 1, offset);
    CADacomb::GUID                                   cPortId = cPort->getId();
    child->addPort(std::move(cPort));
    graph.addNode(std::move(child));

    CADacomb::SceneGraph::PortConnection conn;
    conn.setParentNodeId(parentId);
    conn.setParentPortId(pPortId);
    conn.setChildNodeId(childId);
    conn.setChildPortId(cPortId);
    REQUIRE(graph.connect(conn));

    CHECK_FALSE(graph.getConnection(conn.getId()).expired());
    CHECK(graph.getWorldTransform(childId) == glm::inverse(offset));

    CHECK(graph.disconnect(conn.getId()));
    CHECK(graph.getConnection(conn.getId()).expired());
    CHECK(graph.getWorldTransform(childId) == glm::dmat4(1.0));

    REQUIRE(graph.connect(conn));
    CHECK(graph.removeNode(parentId));
    CHECK(graph.getConnections().empty());
    CHECK(graph.getNode(parentId).expired());
    CHECK_THROWS_AS(graph.getWorldTransform(parentId), std::out_of_range);
}

TEST_CASE("SceneGraph/OwnedRootWithBasePortAndOriginPortAssets")
{
    CADacomb::SceneGraph::SceneGraph graph;

    std::shared_ptr<CADacomb::SceneGraph::SceneNode> root = graph.getRootNode().lock();
    REQUIRE(root != nullptr);
    CHECK(graph.getWorldTransform(root->getId()) == glm::dmat4(1.0));
    CHECK_FALSE(graph.removeNode(root->getId()));
    REQUIRE(root->getPorts().size() == 1);

    CADacomb::GUID rootMatrixPortId = root->getPorts()[0]->getId();

    std::unique_ptr<CADacomb::SceneGraph::SceneNode>  asset1         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                    asset1Id       = asset1->getId();
    std::unique_ptr<CADacomb::SceneGraph::OriginPort> asset1Origin   = std::make_unique<CADacomb::SceneGraph::OriginPort>();
    CADacomb::GUID                                    asset1OriginId = asset1Origin->getId();
    asset1->addPort(std::move(asset1Origin));
    graph.addNode(std::move(asset1));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode>  asset2         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                    asset2Id       = asset2->getId();
    std::unique_ptr<CADacomb::SceneGraph::OriginPort> asset2Origin   = std::make_unique<CADacomb::SceneGraph::OriginPort>();
    CADacomb::GUID                                    asset2OriginId = asset2Origin->getId();
    asset2->addPort(std::move(asset2Origin));
    graph.addNode(std::move(asset2));

    glm::dmat4                           transform1 = glm::translate(glm::dmat4(1.0), glm::dvec3(2.0, 3.0, 4.0));
    CADacomb::SceneGraph::PortConnection conn1;
    conn1.setParentNodeId(root->getId());
    conn1.setParentPortId(rootMatrixPortId);
    conn1.setLocalOffset(transform1);
    conn1.setChildNodeId(asset1Id);
    conn1.setChildPortId(asset1OriginId);
    REQUIRE(graph.connect(conn1));

    glm::dmat4                           transform2 = glm::translate(glm::dmat4(1.0), glm::dvec3(-5.0, 1.0, 0.0)) * glm::rotate(glm::dmat4(1.0), glm::radians(90.0), glm::dvec3(0.0, 1.0, 0.0));
    CADacomb::SceneGraph::PortConnection conn2;
    conn2.setParentNodeId(root->getId());
    conn2.setParentPortId(rootMatrixPortId);
    conn2.setLocalOffset(transform2);
    conn2.setChildNodeId(asset2Id);
    conn2.setChildPortId(asset2OriginId);
    REQUIRE(graph.connect(conn2));

    CHECK(graph.getWorldTransform(asset1Id) == transform1);
    CHECK(graph.getWorldTransform(asset2Id) == transform2);

    glm::dmat4                                            updatedTransform1 = glm::translate(glm::dmat4(1.0), glm::dvec3(9.0, 8.0, 7.0));
    std::shared_ptr<CADacomb::SceneGraph::PortConnection> mutableConn1      = graph.getConnection(conn1.getId()).lock();
    REQUIRE(mutableConn1 != nullptr);
    mutableConn1->setLocalOffset(updatedTransform1);
    CHECK(graph.getWorldTransform(asset1Id) == updatedTransform1);

    std::unique_ptr<CADacomb::SceneGraph::SceneNode>  externalParent = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                    externalId     = externalParent->getId();
    std::unique_ptr<CADacomb::SceneGraph::OriginPort> extOrigin      = std::make_unique<CADacomb::SceneGraph::OriginPort>();
    CADacomb::GUID                                    extOriginId    = extOrigin->getId();
    externalParent->addPort(std::move(extOrigin));
    graph.addNode(std::move(externalParent));

    CADacomb::SceneGraph::PortConnection attachRootAsChild;
    attachRootAsChild.setParentNodeId(externalId);
    attachRootAsChild.setParentPortId(extOriginId);
    attachRootAsChild.setChildNodeId(root->getId());
    attachRootAsChild.setChildPortId(rootMatrixPortId);
    attachRootAsChild.setChildParameters({});
    CHECK_FALSE(graph.canConnect(attachRootAsChild));
}

TEST_CASE("SceneGraph/QueryApiAndPortWorldTransform")
{
    CADacomb::SceneGraph::SceneGraph                 graph;
    std::shared_ptr<CADacomb::SceneGraph::SceneNode> root             = graph.getRootNode().lock();
    CADacomb::GUID                                   rootMatrixPortId = root->getPorts()[0]->getId();

    std::unique_ptr<CADacomb::SceneGraph::SceneNode>  parent         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                    parentId       = parent->getId();
    std::unique_ptr<CADacomb::SceneGraph::OriginPort> parentOrigin   = std::make_unique<CADacomb::SceneGraph::OriginPort>();
    CADacomb::GUID                                    parentOriginId = parentOrigin->getId();
    std::unique_ptr<CADacomb::SceneGraph::FixedPort>  parentSocket   = std::make_unique<CADacomb::SceneGraph::FixedPort>();
    CADacomb::GUID                                    parentSocketId = parentSocket->getId();
    glm::dmat4                                        socketOffset   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 3.0, 0.0));
    parentSocket->setTransformation(socketOffset);
    parent->addPort(std::move(parentOrigin));
    parent->addPort(std::move(parentSocket));
    graph.addNode(std::move(parent));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode>  child         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                    childId       = child->getId();
    std::unique_ptr<CADacomb::SceneGraph::OriginPort> childOrigin   = std::make_unique<CADacomb::SceneGraph::OriginPort>();
    CADacomb::GUID                                    childOriginId = childOrigin->getId();
    child->addPort(std::move(childOrigin));
    graph.addNode(std::move(child));

    glm::dmat4                           parentTransform = glm::translate(glm::dmat4(1.0), glm::dvec3(10.0, 0.0, 0.0));
    CADacomb::SceneGraph::PortConnection rootToParent;
    rootToParent.setParentNodeId(root->getId());
    rootToParent.setParentPortId(rootMatrixPortId);
    rootToParent.setLocalOffset(parentTransform);
    rootToParent.setChildNodeId(parentId);
    rootToParent.setChildPortId(parentOriginId);
    REQUIRE(graph.connect(rootToParent));

    CADacomb::SceneGraph::PortConnection parentToChild;
    parentToChild.setParentNodeId(parentId);
    parentToChild.setParentPortId(parentSocketId);
    parentToChild.setChildNodeId(childId);
    parentToChild.setChildPortId(childOriginId);
    REQUIRE(graph.connect(parentToChild));

    CADacomb::SceneGraph::PortConnection rootLink;
    rootLink.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    rootLink.setParentNodeId(root->getId());
    rootLink.setParentPortId(rootMatrixPortId);
    rootLink.setParentParameters({});
    rootLink.setChildNodeId(childId);
    rootLink.setChildPortId(childOriginId);
    REQUIRE(graph.connect(rootLink));

    CHECK(graph.getParentAttachment(root->getId()).expired());
    REQUIRE(graph.getParentAttachment(childId).lock() != nullptr);
    CHECK(graph.getParentAttachment(childId).lock()->getId() == parentToChild.getId());

    std::vector<std::weak_ptr<const CADacomb::SceneGraph::PortConnection>> rootChildren = graph.getChildAttachments(root->getId());
    REQUIRE(rootChildren.size() == 1);
    CHECK(rootChildren[0].lock()->getId() == rootToParent.getId());

    CHECK(graph.getConnections(childId).size() == 2);
    CHECK(graph.getConnections(parentId, parentSocketId).size() == 1);
    CHECK(graph.getConnections(root->getId(), rootMatrixPortId).size() == 2);

    CHECK(graph.getPortWorldTransform(parentId, parentSocketId, {}) == parentTransform * socketOffset);
    CHECK_THROWS_AS(graph.getPortWorldTransform(CADacomb::GUID::random(), parentSocketId, {}), std::out_of_range);
    CHECK_THROWS_AS(graph.getPortWorldTransform(parentId, CADacomb::GUID::random(), {}), std::out_of_range);
}

TEST_CASE("SceneGraph/GetPortOwner")
{
    CADacomb::SceneGraph::SceneGraph graph;
    auto                             node   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                   nodeId = node->getId();
    auto                             port   = std::make_unique<CADacomb::SceneGraph::BasePort>();
    CADacomb::GUID                   portId = port->getId();
    node->addPort(std::move(port));
    graph.addNode(std::move(node));

    std::shared_ptr<const CADacomb::SceneGraph::SceneNode> owner = graph.getPortOwner(portId).lock();
    REQUIRE(owner != nullptr);
    CHECK(owner->getId() == nodeId);
    CHECK(graph.getPortOwner(CADacomb::GUID::random()).expired());
}
#endif
