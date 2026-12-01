#include "SceneGraph.h"

#include "CADacomb/Scene/SceneGraph/Port/MatrixPort.h"

#include <algorithm>
#include <stdexcept>

namespace CADacomb::SceneGraph
{
    SceneGraph::SceneGraph()
    {
        rootNode = std::make_shared<SceneNode>();
        rootNode->addPort(std::make_unique<MatrixPort>());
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

    const std::vector<std::shared_ptr<SceneNode>>& SceneGraph::getNodes() const
    {
        return nodes;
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

        std::shared_ptr<const SceneNode> parentNode = getNode(parentNodeId).lock();
        std::shared_ptr<const SceneNode> childNode  = getNode(childNodeId).lock();
        if (parentNode == nullptr || childNode == nullptr)
        {
            return false;
        }

        std::shared_ptr<const Port> parentPort = parentNode->getPort(parentPortId).lock();
        std::shared_ptr<const Port> childPort  = childNode->getPort(childPortId).lock();
        if (parentPort == nullptr || childPort == nullptr)
        {
            return false;
        }

        if (!parentPort->isCompatibleWith(*childPort))
        {
            return false;
        }

        if (connection.getParentParameters().size() != parentPort->getDimensionCount() || connection.getChildParameters().size() != childPort->getDimensionCount())
        {
            return false;
        }

        ConnectionMode mode = connection.getMode();
        if (mode == ConnectionMode::Attach)
        {
            if (childNodeId == rootNode->getId())
            {
                return false;
            }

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
        glm::dmat4                       parentPortMatrix = parentPort->evaluate(parentAttachment->getParentParameters());
        glm::dmat4                       childPortMatrix  = childPort->evaluate(parentAttachment->getChildParameters());

        return parentWorld * parentPortMatrix * glm::inverse(childPortMatrix);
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

        return getWorldTransform(nodeId) * port->evaluate(parameters);
    }

    nlohmann::json SceneGraph::toJson() const
    {
        nlohmann::json json;
        json["Version"]    = 1;
        json["RootNodeId"] = rootNode->getId().toString();

        nlohmann::json nodesJson = nlohmann::json::array();
        for (const std::shared_ptr<SceneNode>& node : nodes)
        {
            nodesJson.push_back(node->toJson());
        }
        json["Nodes"] = nodesJson;

        nlohmann::json connectionsJson = nlohmann::json::array();
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            connectionsJson.push_back(connection->toJson());
        }
        json["Connections"] = connectionsJson;

        return json;
    }

    void SceneGraph::fromJson(const nlohmann::json& json, const PortFactory& portFactory)
    {
        int version = json.at("Version").get<int>();
        if (version != 1)
        {
            throw std::runtime_error("Unsupported SceneGraph version");
        }

        GUID                                    loadedRootId(json.at("RootNodeId").get<std::string>());
        std::shared_ptr<SceneNode>              loadedRootNode;
        std::vector<std::shared_ptr<SceneNode>> loadedNodes;

        const nlohmann::json& nodesJson = json.at("Nodes");
        for (const nlohmann::json& nodeJson : nodesJson)
        {
            std::shared_ptr<SceneNode> loadedNode = std::shared_ptr<SceneNode>(SceneNode::fromJson(nodeJson, portFactory));
            if (loadedNode->getId() == loadedRootId)
            {
                loadedRootNode = loadedNode;
            }
            loadedNodes.push_back(loadedNode);
        }

        if (loadedRootNode == nullptr)
        {
            throw std::runtime_error("RootNodeId not found in SceneGraph JSON");
        }

        nodes    = std::move(loadedNodes);
        rootNode = loadedRootNode;
        connections.clear();

        const nlohmann::json& connectionsJson = json.at("Connections");
        for (const nlohmann::json& connectionJson : connectionsJson)
        {
            PortConnection loadedConnection = PortConnection::fromJson(connectionJson);
            if (!connect(loadedConnection))
            {
                throw std::runtime_error("Invalid PortConnection in SceneGraph JSON");
            }
        }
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

    size_t SceneGraph::getConnectionCount(const GUID& nodeId, const GUID& portId, ConnectionMode mode) const
    {
        size_t count = 0;
        for (const std::shared_ptr<PortConnection>& connection : connections)
        {
            if (connection->getMode() != mode)
            {
                continue;
            }
            if ((connection->getParentNodeId() == nodeId && connection->getParentPortId() == portId) || (connection->getChildNodeId() == nodeId && connection->getChildPortId() == portId))
            {
                count++;
            }
        }
        return count;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Scene/SceneGraph/Port/FixedPort.h"
#include "CADacomb/Scene/SceneGraph/Port/MatrixPort.h"
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"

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
    glm::dmat4                       evaluate(const std::vector<double>& parameters) const override;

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

glm::dmat4 MockFixedPort::evaluate(const std::vector<double>&) const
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
    glm::dmat4                       evaluate(const std::vector<double>& parameters) const override;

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

glm::dmat4 MockAxisPort::evaluate(const std::vector<double>& parameters) const
{
    glm::dmat4 offset   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 0.0, parameters[0]));
    glm::dmat4 rotation = glm::rotate(glm::dmat4(1.0), parameters[1], glm::dvec3(0.0, 0.0, 1.0));
    return baseTransform * offset * rotation;
}

TEST_CASE("SceneGraph/GenderAndTypeCompatibility")
{
    CADacomb::SceneGraph::SceneGraph graph;

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> parent     = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   parentId   = parent->getId();
    std::unique_ptr<MockFixedPort>                   pMale      = std::make_unique<MockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Male, 4, 4, glm::dmat4(1.0));
    std::unique_ptr<MockFixedPort>                   pFemale    = std::make_unique<MockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Female, 4, 4, glm::dmat4(1.0));
    std::unique_ptr<MockFixedPort>                   pNeutral   = std::make_unique<MockFixedPort>("Rail", CADacomb::SceneGraph::PortGender::Neutral, 4, 4, glm::dmat4(1.0));
    CADacomb::GUID                                   pMaleId    = pMale->getId();
    CADacomb::GUID                                   pFemaleId  = pFemale->getId();
    CADacomb::GUID                                   pNeutralId = pNeutral->getId();
    parent->addPort(std::move(pMale));
    parent->addPort(std::move(pFemale));
    parent->addPort(std::move(pNeutral));
    graph.addNode(std::move(parent));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> child      = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   childId    = child->getId();
    std::unique_ptr<MockFixedPort>                   cFemale    = std::make_unique<MockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Female, 1, 1, glm::dmat4(1.0));
    std::unique_ptr<MockFixedPort>                   cMale      = std::make_unique<MockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Male, 1, 1, glm::dmat4(1.0));
    std::unique_ptr<MockFixedPort>                   cBolt      = std::make_unique<MockFixedPort>("Bolt", CADacomb::SceneGraph::PortGender::Female, 1, 1, glm::dmat4(1.0));
    std::unique_ptr<MockFixedPort>                   cNeutral   = std::make_unique<MockFixedPort>("Rail", CADacomb::SceneGraph::PortGender::Neutral, 1, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   cFemaleId  = cFemale->getId();
    CADacomb::GUID                                   cMaleId    = cMale->getId();
    CADacomb::GUID                                   cBoltId    = cBolt->getId();
    CADacomb::GUID                                   cNeutralId = cNeutral->getId();
    child->addPort(std::move(cFemale));
    child->addPort(std::move(cMale));
    child->addPort(std::move(cBolt));
    child->addPort(std::move(cNeutral));
    graph.addNode(std::move(child));

    CADacomb::SceneGraph::PortConnection attempt;
    attempt.setParentNodeId(parentId);
    attempt.setChildNodeId(childId);

    attempt.setParentPortId(pMaleId);
    attempt.setChildPortId(cMaleId);
    CHECK_FALSE(graph.canConnect(attempt));

    attempt.setParentPortId(pFemaleId);
    attempt.setChildPortId(cFemaleId);
    CHECK_FALSE(graph.canConnect(attempt));

    attempt.setParentPortId(pMaleId);
    attempt.setChildPortId(cNeutralId);
    CHECK_FALSE(graph.canConnect(attempt));

    attempt.setParentPortId(pMaleId);
    attempt.setChildPortId(cBoltId);
    CHECK_FALSE(graph.canConnect(attempt));

    attempt.setParentPortId(pMaleId);
    attempt.setChildPortId(cFemaleId);
    CHECK(graph.canConnect(attempt));

    attempt.setParentPortId(pNeutralId);
    attempt.setChildPortId(cNeutralId);
    CHECK(graph.canConnect(attempt));

    attempt.setParentPortId(pFemaleId);
    attempt.setChildPortId(cMaleId);
    CHECK(graph.connect(attempt));
    CHECK(graph.getConnections().size() == 1);
}

TEST_CASE("SceneGraph/SlotCapacityAndDimensionValidation")
{
    CADacomb::SceneGraph::SceneGraph graph;

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> hub     = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   hubId   = hub->getId();
    std::unique_ptr<MockFixedPort>                   oneSlot = std::make_unique<MockFixedPort>("Socket", CADacomb::SceneGraph::PortGender::Female, 1, 1, glm::dmat4(1.0));
    std::unique_ptr<MockAxisPort>                    rail =
      std::make_unique<MockAxisPort>("GuideRail", CADacomb::SceneGraph::PortGender::Neutral, std::numeric_limits<size_t>::max(), std::numeric_limits<size_t>::max(), glm::dmat4(1.0));
    CADacomb::GUID oneSlotId = oneSlot->getId();
    CADacomb::GUID railId    = rail->getId();
    hub->addPort(std::move(oneSlot));
    hub->addPort(std::move(rail));
    graph.addNode(std::move(hub));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> plug1    = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   plug1Id  = plug1->getId();
    std::unique_ptr<MockFixedPort>                   p1Port   = std::make_unique<MockFixedPort>("Socket", CADacomb::SceneGraph::PortGender::Male, 1, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   p1PortId = p1Port->getId();
    plug1->addPort(std::move(p1Port));
    graph.addNode(std::move(plug1));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> plug2    = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   plug2Id  = plug2->getId();
    std::unique_ptr<MockFixedPort>                   p2Port   = std::make_unique<MockFixedPort>("Socket", CADacomb::SceneGraph::PortGender::Male, 1, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   p2PortId = p2Port->getId();
    plug2->addPort(std::move(p2Port));
    graph.addNode(std::move(plug2));

    CADacomb::SceneGraph::PortConnection plugConn1;
    plugConn1.setParentNodeId(hubId);
    plugConn1.setParentPortId(oneSlotId);
    plugConn1.setChildNodeId(plug1Id);
    plugConn1.setChildPortId(p1PortId);
    CHECK(graph.connect(plugConn1));

    CADacomb::SceneGraph::PortConnection plugConn2;
    plugConn2.setParentNodeId(hubId);
    plugConn2.setParentPortId(oneSlotId);
    plugConn2.setChildNodeId(plug2Id);
    plugConn2.setChildPortId(p2PortId);
    CHECK_FALSE(graph.connect(plugConn2));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> clamp1   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   clamp1Id = clamp1->getId();
    std::unique_ptr<MockFixedPort>                   c1Port   = std::make_unique<MockFixedPort>("GuideRail", CADacomb::SceneGraph::PortGender::Neutral, 1, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   c1PortId = c1Port->getId();
    clamp1->addPort(std::move(c1Port));
    graph.addNode(std::move(clamp1));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> clamp2   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   clamp2Id = clamp2->getId();
    std::unique_ptr<MockFixedPort>                   c2Port   = std::make_unique<MockFixedPort>("GuideRail", CADacomb::SceneGraph::PortGender::Neutral, 1, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   c2PortId = c2Port->getId();
    clamp2->addPort(std::move(c2Port));
    graph.addNode(std::move(clamp2));

    CADacomb::SceneGraph::PortConnection railConn;
    railConn.setParentNodeId(hubId);
    railConn.setParentPortId(railId);
    railConn.setChildNodeId(clamp1Id);
    railConn.setChildPortId(c1PortId);

    railConn.setParentParameters({ 1.0 });
    CHECK_FALSE(graph.connect(railConn));

    railConn.setParentParameters({ 1.0, 0.0 });
    railConn.setChildParameters({ 0.5 });
    CHECK_FALSE(graph.connect(railConn));

    railConn.setChildParameters({});
    CHECK(graph.connect(railConn));

    CADacomb::SceneGraph::PortConnection railConn2;
    railConn2.setParentNodeId(hubId);
    railConn2.setParentPortId(railId);
    railConn2.setParentParameters({ 2.5, 1.0 });
    railConn2.setChildNodeId(clamp2Id);
    railConn2.setChildPortId(c2PortId);
    CHECK(graph.connect(railConn2));
    CHECK(graph.getConnections().size() == 3);
}

TEST_CASE("SceneGraph/TopologyRejectsSelfSingleParentAndCycles")
{
    CADacomb::SceneGraph::SceneGraph graph;

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> nodeA   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   nodeAId = nodeA->getId();
    std::unique_ptr<MockFixedPort>                   aOut    = std::make_unique<MockFixedPort>("Link", CADacomb::SceneGraph::PortGender::Neutral, 2, 2, glm::dmat4(1.0));
    std::unique_ptr<MockFixedPort>                   aIn     = std::make_unique<MockFixedPort>("Link", CADacomb::SceneGraph::PortGender::Neutral, 2, 2, glm::dmat4(1.0));
    CADacomb::GUID                                   aOutId  = aOut->getId();
    CADacomb::GUID                                   aInId   = aIn->getId();
    nodeA->addPort(std::move(aOut));
    nodeA->addPort(std::move(aIn));
    graph.addNode(std::move(nodeA));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> nodeB   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   nodeBId = nodeB->getId();
    std::unique_ptr<MockFixedPort>                   bOut    = std::make_unique<MockFixedPort>("Link", CADacomb::SceneGraph::PortGender::Neutral, 2, 2, glm::dmat4(1.0));
    CADacomb::GUID                                   bOutId  = bOut->getId();
    nodeB->addPort(std::move(bOut));
    graph.addNode(std::move(nodeB));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> nodeC   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   nodeCId = nodeC->getId();
    std::unique_ptr<MockFixedPort>                   cOut    = std::make_unique<MockFixedPort>("Link", CADacomb::SceneGraph::PortGender::Neutral, 2, 2, glm::dmat4(1.0));
    CADacomb::GUID                                   cOutId  = cOut->getId();
    nodeC->addPort(std::move(cOut));
    graph.addNode(std::move(nodeC));

    CADacomb::SceneGraph::PortConnection selfConn;
    selfConn.setParentNodeId(nodeAId);
    selfConn.setParentPortId(aOutId);
    selfConn.setChildNodeId(nodeAId);
    selfConn.setChildPortId(aInId);
    CHECK_FALSE(graph.connect(selfConn));

    CADacomb::SceneGraph::PortConnection connAB;
    connAB.setParentNodeId(nodeAId);
    connAB.setParentPortId(aOutId);
    connAB.setChildNodeId(nodeBId);
    connAB.setChildPortId(bOutId);
    CHECK(graph.connect(connAB));

    CADacomb::SceneGraph::PortConnection connBC;
    connBC.setParentNodeId(nodeBId);
    connBC.setParentPortId(bOutId);
    connBC.setChildNodeId(nodeCId);
    connBC.setChildPortId(cOutId);
    CHECK(graph.connect(connBC));

    CADacomb::SceneGraph::PortConnection duplicateParent;
    duplicateParent.setParentNodeId(nodeCId);
    duplicateParent.setParentPortId(cOutId);
    duplicateParent.setChildNodeId(nodeBId);
    duplicateParent.setChildPortId(bOutId);
    CHECK_FALSE(graph.connect(duplicateParent));

    CADacomb::SceneGraph::PortConnection cycle;
    cycle.setParentNodeId(nodeCId);
    cycle.setParentPortId(cOutId);
    cycle.setChildNodeId(nodeAId);
    cycle.setChildPortId(aInId);
    CHECK_FALSE(graph.connect(cycle));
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

    glm::dmat4 expectedParentPortWorld = rootWorld * lockedRail->evaluate({ railOffset, railRotation });
    glm::dmat4 actualChildPortWorld    = childWorld * lockedChildAdapter->evaluate({});
    for (int col = 0; col < 4; col++)
    {
        for (int row = 0; row < 4; row++)
        {
            CHECK(actualChildPortWorld[col][row] == Catch::Approx(expectedParentPortWorld[col][row]).margin(1e-12));
        }
    }

    glm::dmat4 expectedChildSocketWorld = childWorld * lockedChildSocket->evaluate({});
    glm::dmat4 actualGrandChildPinWorld = grandChildWorld * lockedGrandPin->evaluate({});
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

TEST_CASE("SceneGraph/OwnedRootWithMatrixPortAndOriginPortAssets")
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
    conn1.setParentParameters(CADacomb::SceneGraph::MatrixPort::toParameters(transform1));
    conn1.setChildNodeId(asset1Id);
    conn1.setChildPortId(asset1OriginId);
    REQUIRE(graph.connect(conn1));

    glm::dmat4                           transform2 = glm::translate(glm::dmat4(1.0), glm::dvec3(-5.0, 1.0, 0.0)) * glm::rotate(glm::dmat4(1.0), glm::radians(90.0), glm::dvec3(0.0, 1.0, 0.0));
    CADacomb::SceneGraph::PortConnection conn2;
    conn2.setParentNodeId(root->getId());
    conn2.setParentPortId(rootMatrixPortId);
    conn2.setParentParameters(CADacomb::SceneGraph::MatrixPort::toParameters(transform2));
    conn2.setChildNodeId(asset2Id);
    conn2.setChildPortId(asset2OriginId);
    REQUIRE(graph.connect(conn2));

    CHECK(graph.getWorldTransform(asset1Id) == transform1);
    CHECK(graph.getWorldTransform(asset2Id) == transform2);

    glm::dmat4                                            updatedTransform1 = glm::translate(glm::dmat4(1.0), glm::dvec3(9.0, 8.0, 7.0));
    std::shared_ptr<CADacomb::SceneGraph::PortConnection> mutableConn1      = graph.getConnection(conn1.getId()).lock();
    REQUIRE(mutableConn1 != nullptr);
    mutableConn1->setParentParameters(CADacomb::SceneGraph::MatrixPort::toParameters(updatedTransform1));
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
    attachRootAsChild.setChildParameters(CADacomb::SceneGraph::MatrixPort::toParameters(glm::dmat4(1.0)));
    CHECK_FALSE(graph.canConnect(attachRootAsChild));
}

TEST_CASE("SceneGraph/LinkOnlyPortOneToOneEnforcement")
{
    CADacomb::SceneGraph::SceneGraph graph;

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> emitter   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   emitterId = emitter->getId();
    std::unique_ptr<MockFixedPort>                   outPort   = std::make_unique<MockFixedPort>("Signal", CADacomb::SceneGraph::PortGender::Male, 0, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   outPortId = outPort->getId();
    emitter->addPort(std::move(outPort));
    graph.addNode(std::move(emitter));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> receiver1   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   receiver1Id = receiver1->getId();
    std::unique_ptr<MockFixedPort>                   inPort1     = std::make_unique<MockFixedPort>("Signal", CADacomb::SceneGraph::PortGender::Female, 0, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   inPort1Id   = inPort1->getId();
    receiver1->addPort(std::move(inPort1));
    graph.addNode(std::move(receiver1));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> receiver2   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   receiver2Id = receiver2->getId();
    std::unique_ptr<MockFixedPort>                   inPort2     = std::make_unique<MockFixedPort>("Signal", CADacomb::SceneGraph::PortGender::Female, 0, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   inPort2Id   = inPort2->getId();
    receiver2->addPort(std::move(inPort2));
    graph.addNode(std::move(receiver2));

    CADacomb::SceneGraph::PortConnection attachAttempt;
    attachAttempt.setMode(CADacomb::SceneGraph::ConnectionMode::Attach);
    attachAttempt.setParentNodeId(emitterId);
    attachAttempt.setParentPortId(outPortId);
    attachAttempt.setChildNodeId(receiver1Id);
    attachAttempt.setChildPortId(inPort1Id);
    CHECK_FALSE(graph.connect(attachAttempt));

    CADacomb::SceneGraph::PortConnection link1;
    link1.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    link1.setParentNodeId(emitterId);
    link1.setParentPortId(outPortId);
    link1.setChildNodeId(receiver1Id);
    link1.setChildPortId(inPort1Id);
    CHECK(graph.connect(link1));

    CADacomb::SceneGraph::PortConnection link2;
    link2.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    link2.setParentNodeId(emitterId);
    link2.setParentPortId(outPortId);
    link2.setChildNodeId(receiver2Id);
    link2.setChildPortId(inPort2Id);
    CHECK_FALSE(graph.connect(link2));
}

TEST_CASE("SceneGraph/CameraTargetLinkWhileAttachedAndCyclicLinks")
{
    CADacomb::SceneGraph::SceneGraph                 graph;
    std::shared_ptr<CADacomb::SceneGraph::SceneNode> root             = graph.getRootNode().lock();
    CADacomb::GUID                                   rootMatrixPortId = root->getPorts()[0]->getId();

    std::unique_ptr<CADacomb::SceneGraph::SceneNode>  asset         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                    assetId       = asset->getId();
    std::unique_ptr<CADacomb::SceneGraph::OriginPort> assetOrigin   = std::make_unique<CADacomb::SceneGraph::OriginPort>();
    CADacomb::GUID                                    assetOriginId = assetOrigin->getId();
    asset->addPort(std::move(assetOrigin));
    graph.addNode(std::move(asset));

    glm::dmat4                           assetTransform = glm::translate(glm::dmat4(1.0), glm::dvec3(3.0, 4.0, 5.0));
    CADacomb::SceneGraph::PortConnection attachAsset;
    attachAsset.setParentNodeId(root->getId());
    attachAsset.setParentPortId(rootMatrixPortId);
    attachAsset.setParentParameters(CADacomb::SceneGraph::MatrixPort::toParameters(assetTransform));
    attachAsset.setChildNodeId(assetId);
    attachAsset.setChildPortId(assetOriginId);
    REQUIRE(graph.connect(attachAsset));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> camera1         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   camera1Id       = camera1->getId();
    std::unique_ptr<MockFixedPort>                   camera1Target   = std::make_unique<MockFixedPort>("Base", CADacomb::SceneGraph::PortGender::Female, 0, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   camera1TargetId = camera1Target->getId();
    camera1->addPort(std::move(camera1Target));
    graph.addNode(std::move(camera1));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> camera2         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   camera2Id       = camera2->getId();
    std::unique_ptr<MockFixedPort>                   camera2Target   = std::make_unique<MockFixedPort>("Base", CADacomb::SceneGraph::PortGender::Female, 0, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   camera2TargetId = camera2Target->getId();
    camera2->addPort(std::move(camera2Target));
    graph.addNode(std::move(camera2));

    CADacomb::SceneGraph::PortConnection cam1Link;
    cam1Link.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    cam1Link.setParentNodeId(camera1Id);
    cam1Link.setParentPortId(camera1TargetId);
    cam1Link.setChildNodeId(assetId);
    cam1Link.setChildPortId(assetOriginId);
    CHECK(graph.connect(cam1Link));

    CADacomb::SceneGraph::PortConnection cam2Link;
    cam2Link.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    cam2Link.setParentNodeId(camera2Id);
    cam2Link.setParentPortId(camera2TargetId);
    cam2Link.setChildNodeId(assetId);
    cam2Link.setChildPortId(assetOriginId);
    CHECK(graph.connect(cam2Link));

    CHECK(graph.getWorldTransform(assetId) == assetTransform);
    CHECK(graph.getWorldTransform(camera1Id) == glm::dmat4(1.0));
    CHECK(graph.getWorldTransform(camera2Id) == glm::dmat4(1.0));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> nodeA   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   nodeAId = nodeA->getId();
    std::unique_ptr<MockFixedPort>                   portA   = std::make_unique<MockFixedPort>("Peer", CADacomb::SceneGraph::PortGender::Neutral, 0, 2, glm::dmat4(1.0));
    CADacomb::GUID                                   portAId = portA->getId();
    nodeA->addPort(std::move(portA));
    graph.addNode(std::move(nodeA));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> nodeB   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   nodeBId = nodeB->getId();
    std::unique_ptr<MockFixedPort>                   portB   = std::make_unique<MockFixedPort>("Peer", CADacomb::SceneGraph::PortGender::Neutral, 0, 2, glm::dmat4(1.0));
    CADacomb::GUID                                   portBId = portB->getId();
    nodeB->addPort(std::move(portB));
    graph.addNode(std::move(nodeB));

    CADacomb::SceneGraph::PortConnection linkAB;
    linkAB.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    linkAB.setParentNodeId(nodeAId);
    linkAB.setParentPortId(portAId);
    linkAB.setChildNodeId(nodeBId);
    linkAB.setChildPortId(portBId);
    CHECK(graph.connect(linkAB));

    CADacomb::SceneGraph::PortConnection linkBA;
    linkBA.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    linkBA.setParentNodeId(nodeBId);
    linkBA.setParentPortId(portBId);
    linkBA.setChildNodeId(nodeAId);
    linkBA.setChildPortId(portAId);
    CHECK(graph.connect(linkBA));

    CHECK(graph.getWorldTransform(nodeAId) == glm::dmat4(1.0));
    CHECK(graph.getWorldTransform(nodeBId) == glm::dmat4(1.0));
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
    rootToParent.setParentParameters(CADacomb::SceneGraph::MatrixPort::toParameters(parentTransform));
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
    rootLink.setParentParameters(CADacomb::SceneGraph::MatrixPort::toParameters(glm::dmat4(1.0)));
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

TEST_CASE("SceneGraph/JsonRoundTrip")
{
    CADacomb::SceneGraph::SceneGraph                 graph;
    std::shared_ptr<CADacomb::SceneGraph::SceneNode> root             = graph.getRootNode().lock();
    CADacomb::GUID                                   rootId           = root->getId();
    CADacomb::GUID                                   rootMatrixPortId = root->getPorts()[0]->getId();

    std::unique_ptr<CADacomb::SceneGraph::SceneNode>  parent         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                    parentId       = parent->getId();
    std::unique_ptr<CADacomb::SceneGraph::OriginPort> parentOrigin   = std::make_unique<CADacomb::SceneGraph::OriginPort>();
    CADacomb::GUID                                    parentOriginId = parentOrigin->getId();
    std::unique_ptr<CADacomb::SceneGraph::FixedPort>  parentSocket   = std::make_unique<CADacomb::SceneGraph::FixedPort>();
    CADacomb::GUID                                    parentSocketId = parentSocket->getId();
    glm::dmat4                                        socketOffset   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 2.0, 0.0));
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

    glm::dmat4                           parentTransform = glm::translate(glm::dmat4(1.0), glm::dvec3(4.0, 5.0, 6.0));
    CADacomb::SceneGraph::PortConnection rootToParent;
    rootToParent.setParentNodeId(rootId);
    rootToParent.setParentPortId(rootMatrixPortId);
    rootToParent.setParentParameters(CADacomb::SceneGraph::MatrixPort::toParameters(parentTransform));
    rootToParent.setChildNodeId(parentId);
    rootToParent.setChildPortId(parentOriginId);
    REQUIRE(graph.connect(rootToParent));

    CADacomb::SceneGraph::PortConnection parentToChild;
    parentToChild.setParentNodeId(parentId);
    parentToChild.setParentPortId(parentSocketId);
    parentToChild.setChildNodeId(childId);
    parentToChild.setChildPortId(childOriginId);
    REQUIRE(graph.connect(parentToChild));

    nlohmann::json                    json = graph.toJson();
    CADacomb::SceneGraph::PortFactory portFactory;
    CADacomb::SceneGraph::SceneGraph  loaded;
    loaded.fromJson(json, portFactory);

    REQUIRE(loaded.getRootNode().lock() != nullptr);
    CHECK(loaded.getRootNode().lock()->getId() == rootId);
    CHECK(loaded.getNodes().size() == 3);
    CHECK(loaded.getConnections().size() == 2);
    CHECK(loaded.getWorldTransform(parentId) == parentTransform);
    CHECK(loaded.getWorldTransform(childId) == parentTransform * socketOffset);
}
#endif
