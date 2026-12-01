#include "SceneNode.h"

#include <algorithm>

namespace CADacomb::SceneGraph
{
    SceneNode::SceneNode()
      : id(GUID::random())
    {
    }

    SceneNode::~SceneNode() {}

    void SceneNode::addPort(std::unique_ptr<Port> port)
    {
        ports.push_back(std::shared_ptr<Port>(std::move(port)));
    }

    bool SceneNode::removePort(const GUID& portId)
    {
        size_t removedCount = std::erase_if(ports, [&portId](const std::shared_ptr<Port>& port) { return port->getId() == portId; });
        return removedCount > 0;
    }

    std::weak_ptr<Port> SceneNode::getPort(const GUID& portId)
    {
        for (const std::shared_ptr<Port>& port : ports)
        {
            if (port->getId() == portId)
            {
                return port;
            }
        }
        return std::weak_ptr<Port>();
    }

    std::weak_ptr<const Port> SceneNode::getPort(const GUID& portId) const
    {
        for (const std::shared_ptr<Port>& port : ports)
        {
            if (port->getId() == portId)
            {
                return port;
            }
        }
        return std::weak_ptr<const Port>();
    }

    void SceneNode::setId(const GUID& id)
    {
        this->id = id;
    }

    const GUID& SceneNode::getId() const
    {
        return id;
    }

    const std::string& SceneNode::getName() const
    {
        return name;
    }

    void SceneNode::setName(const std::string& name)
    {
        this->name = name;
    }

    const std::vector<std::shared_ptr<Port>>& SceneNode::getPorts() const
    {
        return ports;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

class MockNodePort : public CADacomb::SceneGraph::Port
{
  public:
    MockNodePort();
    virtual ~MockNodePort();

    std::string                      getType() const override;
    size_t                           getDimensionCount() const override;
    CADacomb::SceneGraph::PortGender getGender() const override;
    size_t                           getMaxAttachments() const override;
    size_t                           getMaxLinks() const override;
    glm::dmat4                       evaluate(const std::vector<double>& parameters) const override;
};

MockNodePort::MockNodePort() {}

MockNodePort::~MockNodePort() {}

std::string MockNodePort::getType() const
{
    return "Flange";
}

size_t MockNodePort::getDimensionCount() const
{
    return 0;
}

CADacomb::SceneGraph::PortGender MockNodePort::getGender() const
{
    return CADacomb::SceneGraph::PortGender::Female;
}

size_t MockNodePort::getMaxAttachments() const
{
    return 1;
}

size_t MockNodePort::getMaxLinks() const
{
    return 1;
}

glm::dmat4 MockNodePort::evaluate(const std::vector<double>&) const
{
    return glm::dmat4(1.0);
}

TEST_CASE("SceneNode/DefaultConstructionAndSetters")
{
    CADacomb::SceneGraph::SceneNode node;
    CHECK(node.getName() == "SceneNode");
    CHECK_FALSE(node.getId().toString().empty());
    CHECK(node.getPorts().empty());

    CADacomb::GUID customId = CADacomb::GUID::random();
    node.setId(customId);
    node.setName("UpdatedBracket");

    CHECK(node.getId() == customId);
    CHECK(node.getName() == "UpdatedBracket");
}

TEST_CASE("SceneNode/PortManagement")
{
    CADacomb::SceneGraph::SceneNode node;
    std::unique_ptr<MockNodePort>   port   = std::make_unique<MockNodePort>();
    CADacomb::GUID                  portId = port->getId();
    node.addPort(std::move(port));

    CHECK(node.getPorts().size() == 1);
    std::shared_ptr<CADacomb::SceneGraph::Port> lockedPort = node.getPort(portId).lock();
    REQUIRE(lockedPort != nullptr);
    CHECK(lockedPort->getId() == portId);

    const CADacomb::SceneGraph::SceneNode&            constNode   = node;
    std::shared_ptr<const CADacomb::SceneGraph::Port> lockedConst = constNode.getPort(portId).lock();
    REQUIRE(lockedConst != nullptr);
    CHECK(lockedConst->getId() == portId);

    CHECK(node.removePort(portId));
    CHECK(node.getPorts().empty());
    CHECK(node.getPort(portId).expired());
    CHECK_FALSE(node.removePort(CADacomb::GUID::random()));
}
#endif
