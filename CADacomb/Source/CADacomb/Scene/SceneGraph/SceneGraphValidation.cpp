#include "CADacomb/Scene/SceneGraph/SceneGraphValidation.h"

#include "CADacomb/Scene/SceneGraph/SceneGraph.h"
#include "CADacomb/Scene/SceneGraph/Port/Port.h"
#include "CADacomb/Scene/SceneGraph/PortConnection.h"
#include "CADacomb/Scene/SceneGraph/SceneNode.h"

#include <memory>

namespace CADacomb::SceneGraph
{
    SceneGraphValidation::SceneGraphValidation() {}

    SceneGraphValidation::~SceneGraphValidation() {}

    bool SceneGraphValidation::canConnect(const SceneGraph& graph, const PortConnection& connection)
    {
        const GUID& parentNodeId = connection.getParentNodeId();
        const GUID& parentPortId = connection.getParentPortId();
        const GUID& childNodeId  = connection.getChildNodeId();
        const GUID& childPortId  = connection.getChildPortId();

        if (parentNodeId == childNodeId)
        {
            return false;
        }

        std::shared_ptr<const SceneNode> parentNode = graph.getNode(parentNodeId).lock();
        std::shared_ptr<const SceneNode> childNode  = graph.getNode(childNodeId).lock();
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
            std::shared_ptr<const SceneNode> rootNode = graph.getRootNode().lock();
            if (rootNode != nullptr && childNodeId == rootNode->getId())
            {
                return false;
            }

            if (getConnectionCount(graph, parentNodeId, parentPortId, ConnectionMode::Attach) >= parentPort->getMaxAttachments())
            {
                return false;
            }

            if (getConnectionCount(graph, childNodeId, childPortId, ConnectionMode::Attach) >= childPort->getMaxAttachments())
            {
                return false;
            }

            if (!graph.getParentAttachment(childNodeId).expired())
            {
                return false;
            }

            if (isAncestor(graph, childNodeId, parentNodeId))
            {
                return false;
            }

            return true;
        }

        if (getConnectionCount(graph, parentNodeId, parentPortId, ConnectionMode::Link) >= parentPort->getMaxLinks())
        {
            return false;
        }

        if (getConnectionCount(graph, childNodeId, childPortId, ConnectionMode::Link) >= childPort->getMaxLinks())
        {
            return false;
        }

        return true;
    }

    bool SceneGraphValidation::isAncestor(const SceneGraph& graph, const GUID& potentialAncestorId, const GUID& nodeId)
    {
        GUID                                  currentId        = nodeId;
        std::shared_ptr<const PortConnection> parentAttachment = graph.getParentAttachment(currentId).lock();
        while (parentAttachment != nullptr)
        {
            if (parentAttachment->getParentNodeId() == potentialAncestorId)
            {
                return true;
            }
            currentId        = parentAttachment->getParentNodeId();
            parentAttachment = graph.getParentAttachment(currentId).lock();
        }
        return false;
    }

    size_t SceneGraphValidation::getConnectionCount(const SceneGraph& graph, const GUID& nodeId, const GUID& portId, ConnectionMode mode)
    {
        size_t count = 0;
        for (const std::shared_ptr<PortConnection>& connection : graph.getConnections())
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
#include "CADacomb/Scene/SceneGraph/Port/BasePort.h"
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"

#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <limits>

class ValidationMockFixedPort : public CADacomb::SceneGraph::Port
{
  public:
    ValidationMockFixedPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& localTransform);
    virtual ~ValidationMockFixedPort();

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

ValidationMockFixedPort::ValidationMockFixedPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& localTransform)
  : type(type)
  , gender(gender)
  , maxAttachments(maxAttachments)
  , maxLinks(maxLinks)
  , localTransform(localTransform)
{
}

ValidationMockFixedPort::~ValidationMockFixedPort() {}

std::string ValidationMockFixedPort::getClassName() const
{
    return "ValidationMockFixedPort";
}

std::string ValidationMockFixedPort::getType() const
{
    return type;
}

size_t ValidationMockFixedPort::getDimensionCount() const
{
    return 0;
}

CADacomb::SceneGraph::PortGender ValidationMockFixedPort::getGender() const
{
    return gender;
}

size_t ValidationMockFixedPort::getMaxAttachments() const
{
    return maxAttachments;
}

size_t ValidationMockFixedPort::getMaxLinks() const
{
    return maxLinks;
}

glm::dmat4 ValidationMockFixedPort::portToMatrix(const std::vector<double>&) const
{
    return localTransform;
}

class ValidationMockAxisPort : public CADacomb::SceneGraph::Port
{
  public:
    ValidationMockAxisPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& baseTransform);
    virtual ~ValidationMockAxisPort();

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

ValidationMockAxisPort::ValidationMockAxisPort(const std::string& type, CADacomb::SceneGraph::PortGender gender, size_t maxAttachments, size_t maxLinks, const glm::dmat4& baseTransform)
  : type(type)
  , gender(gender)
  , maxAttachments(maxAttachments)
  , maxLinks(maxLinks)
  , baseTransform(baseTransform)
{
}

ValidationMockAxisPort::~ValidationMockAxisPort() {}

std::string ValidationMockAxisPort::getClassName() const
{
    return "ValidationMockAxisPort";
}

std::string ValidationMockAxisPort::getType() const
{
    return type;
}

size_t ValidationMockAxisPort::getDimensionCount() const
{
    return 2;
}

CADacomb::SceneGraph::PortGender ValidationMockAxisPort::getGender() const
{
    return gender;
}

size_t ValidationMockAxisPort::getMaxAttachments() const
{
    return maxAttachments;
}

size_t ValidationMockAxisPort::getMaxLinks() const
{
    return maxLinks;
}

glm::dmat4 ValidationMockAxisPort::portToMatrix(const std::vector<double>& parameters) const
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
    std::unique_ptr<ValidationMockFixedPort>         pMale      = std::make_unique<ValidationMockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Male, 4, 4, glm::dmat4(1.0));
    std::unique_ptr<ValidationMockFixedPort>         pFemale    = std::make_unique<ValidationMockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Female, 4, 4, glm::dmat4(1.0));
    std::unique_ptr<ValidationMockFixedPort>         pNeutral   = std::make_unique<ValidationMockFixedPort>("Rail", CADacomb::SceneGraph::PortGender::Neutral, 4, 4, glm::dmat4(1.0));
    CADacomb::GUID                                   pMaleId    = pMale->getId();
    CADacomb::GUID                                   pFemaleId  = pFemale->getId();
    CADacomb::GUID                                   pNeutralId = pNeutral->getId();
    parent->addPort(std::move(pMale));
    parent->addPort(std::move(pFemale));
    parent->addPort(std::move(pNeutral));
    graph.addNode(std::move(parent));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> child      = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   childId    = child->getId();
    std::unique_ptr<ValidationMockFixedPort>         cFemale    = std::make_unique<ValidationMockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Female, 1, 1, glm::dmat4(1.0));
    std::unique_ptr<ValidationMockFixedPort>         cMale      = std::make_unique<ValidationMockFixedPort>("Flange", CADacomb::SceneGraph::PortGender::Male, 1, 1, glm::dmat4(1.0));
    std::unique_ptr<ValidationMockFixedPort>         cBolt      = std::make_unique<ValidationMockFixedPort>("Bolt", CADacomb::SceneGraph::PortGender::Female, 1, 1, glm::dmat4(1.0));
    std::unique_ptr<ValidationMockFixedPort>         cNeutral   = std::make_unique<ValidationMockFixedPort>("Rail", CADacomb::SceneGraph::PortGender::Neutral, 1, 1, glm::dmat4(1.0));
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
    std::unique_ptr<ValidationMockFixedPort>         oneSlot = std::make_unique<ValidationMockFixedPort>("Socket", CADacomb::SceneGraph::PortGender::Female, 1, 1, glm::dmat4(1.0));
    std::unique_ptr<ValidationMockAxisPort>          rail =
      std::make_unique<ValidationMockAxisPort>("GuideRail", CADacomb::SceneGraph::PortGender::Neutral, std::numeric_limits<size_t>::max(), std::numeric_limits<size_t>::max(), glm::dmat4(1.0));
    CADacomb::GUID oneSlotId = oneSlot->getId();
    CADacomb::GUID railId    = rail->getId();
    hub->addPort(std::move(oneSlot));
    hub->addPort(std::move(rail));
    graph.addNode(std::move(hub));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> plug1    = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   plug1Id  = plug1->getId();
    std::unique_ptr<ValidationMockFixedPort>         p1Port   = std::make_unique<ValidationMockFixedPort>("Socket", CADacomb::SceneGraph::PortGender::Male, 1, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   p1PortId = p1Port->getId();
    plug1->addPort(std::move(p1Port));
    graph.addNode(std::move(plug1));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> plug2    = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   plug2Id  = plug2->getId();
    std::unique_ptr<ValidationMockFixedPort>         p2Port   = std::make_unique<ValidationMockFixedPort>("Socket", CADacomb::SceneGraph::PortGender::Male, 1, 1, glm::dmat4(1.0));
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
    std::unique_ptr<ValidationMockFixedPort>         c1Port   = std::make_unique<ValidationMockFixedPort>("GuideRail", CADacomb::SceneGraph::PortGender::Neutral, 1, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   c1PortId = c1Port->getId();
    clamp1->addPort(std::move(c1Port));
    graph.addNode(std::move(clamp1));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> clamp2   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   clamp2Id = clamp2->getId();
    std::unique_ptr<ValidationMockFixedPort>         c2Port   = std::make_unique<ValidationMockFixedPort>("GuideRail", CADacomb::SceneGraph::PortGender::Neutral, 1, 1, glm::dmat4(1.0));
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
    std::unique_ptr<ValidationMockFixedPort>         aOut    = std::make_unique<ValidationMockFixedPort>("Link", CADacomb::SceneGraph::PortGender::Neutral, 2, 2, glm::dmat4(1.0));
    std::unique_ptr<ValidationMockFixedPort>         aIn     = std::make_unique<ValidationMockFixedPort>("Link", CADacomb::SceneGraph::PortGender::Neutral, 2, 2, glm::dmat4(1.0));
    CADacomb::GUID                                   aOutId  = aOut->getId();
    CADacomb::GUID                                   aInId   = aIn->getId();
    nodeA->addPort(std::move(aOut));
    nodeA->addPort(std::move(aIn));
    graph.addNode(std::move(nodeA));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> nodeB   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   nodeBId = nodeB->getId();
    std::unique_ptr<ValidationMockFixedPort>         bOut    = std::make_unique<ValidationMockFixedPort>("Link", CADacomb::SceneGraph::PortGender::Neutral, 2, 2, glm::dmat4(1.0));
    CADacomb::GUID                                   bOutId  = bOut->getId();
    nodeB->addPort(std::move(bOut));
    graph.addNode(std::move(nodeB));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> nodeC   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   nodeCId = nodeC->getId();
    std::unique_ptr<ValidationMockFixedPort>         cOut    = std::make_unique<ValidationMockFixedPort>("Link", CADacomb::SceneGraph::PortGender::Neutral, 2, 2, glm::dmat4(1.0));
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

TEST_CASE("SceneGraph/LinkOnlyPortOneToOneEnforcement")
{
    CADacomb::SceneGraph::SceneGraph graph;

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> emitter   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   emitterId = emitter->getId();
    std::unique_ptr<ValidationMockFixedPort>         outPort   = std::make_unique<ValidationMockFixedPort>("Signal", CADacomb::SceneGraph::PortGender::Male, 0, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   outPortId = outPort->getId();
    emitter->addPort(std::move(outPort));
    graph.addNode(std::move(emitter));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> receiver1   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   receiver1Id = receiver1->getId();
    std::unique_ptr<ValidationMockFixedPort>         inPort1     = std::make_unique<ValidationMockFixedPort>("Signal", CADacomb::SceneGraph::PortGender::Female, 0, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   inPort1Id   = inPort1->getId();
    receiver1->addPort(std::move(inPort1));
    graph.addNode(std::move(receiver1));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> receiver2   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   receiver2Id = receiver2->getId();
    std::unique_ptr<ValidationMockFixedPort>         inPort2     = std::make_unique<ValidationMockFixedPort>("Signal", CADacomb::SceneGraph::PortGender::Female, 0, 1, glm::dmat4(1.0));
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
    attachAsset.setLocalOffset(assetTransform);
    attachAsset.setChildNodeId(assetId);
    attachAsset.setChildPortId(assetOriginId);
    REQUIRE(graph.connect(attachAsset));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> camera1         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   camera1Id       = camera1->getId();
    std::unique_ptr<ValidationMockFixedPort>         camera1Target   = std::make_unique<ValidationMockFixedPort>("Base", CADacomb::SceneGraph::PortGender::Female, 0, 1, glm::dmat4(1.0));
    CADacomb::GUID                                   camera1TargetId = camera1Target->getId();
    camera1->addPort(std::move(camera1Target));
    graph.addNode(std::move(camera1));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> camera2         = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   camera2Id       = camera2->getId();
    std::unique_ptr<ValidationMockFixedPort>         camera2Target   = std::make_unique<ValidationMockFixedPort>("Base", CADacomb::SceneGraph::PortGender::Female, 0, 1, glm::dmat4(1.0));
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
    std::unique_ptr<ValidationMockFixedPort>         portA   = std::make_unique<ValidationMockFixedPort>("Peer", CADacomb::SceneGraph::PortGender::Neutral, 0, 2, glm::dmat4(1.0));
    CADacomb::GUID                                   portAId = portA->getId();
    nodeA->addPort(std::move(portA));
    graph.addNode(std::move(nodeA));

    std::unique_ptr<CADacomb::SceneGraph::SceneNode> nodeB   = std::make_unique<CADacomb::SceneGraph::SceneNode>();
    CADacomb::GUID                                   nodeBId = nodeB->getId();
    std::unique_ptr<ValidationMockFixedPort>         portB   = std::make_unique<ValidationMockFixedPort>("Peer", CADacomb::SceneGraph::PortGender::Neutral, 0, 2, glm::dmat4(1.0));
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
#endif
