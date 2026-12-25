#include "SceneNode.h"
#include <cassert>
#include "CADacomb/Scene/SceneGraph/Port/Port.h"
#include "CADacomb/Scene/SceneGraph/Port/PortFactory.h"

#include <algorithm>
#include <cassert>
#include <stdexcept>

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

    nlohmann::json SceneNode::toJson() const
    {
        nlohmann::json json;
        json["Version"] = 1;
        json["Id"]      = id.toString();

        nlohmann::json portsJson = nlohmann::json::array();
        for (const std::shared_ptr<Port>& port : ports)
        {
            portsJson.push_back(port->toJson());
        }
        json["Ports"] = portsJson;

        return json;
    }

    std::unique_ptr<SceneNode> SceneNode::fromJson(const nlohmann::json& json, const PortFactory& portFactory)
    {
        assert(json.at("Version").get<int>() == 1);

        std::unique_ptr<SceneNode> node = std::make_unique<SceneNode>();
        node->setId(GUID(json.at("Id").get<std::string>()));

        const nlohmann::json& portsJson = json.at("Ports");
        for (const nlohmann::json& portJson : portsJson)
        {
            node->addPort(portFactory.fromJson(portJson));
        }

        return node;
    }

    void SceneNode::setId(const GUID& id)
    {
        this->id = id;
    }

    const GUID& SceneNode::getId() const
    {
        return id;
    }

    const std::vector<std::shared_ptr<Port>>& SceneNode::getPorts() const
    {
        return ports;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Scene/SceneGraph/Port/FixedPort.h"
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"
#include <cassert>

#include <cassert>
#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

class MockNodePort : public CADacomb::SceneGraph::Port
{
  public:
    MockNodePort();
    virtual ~MockNodePort();

    std::string                      getClassName() const override;
    std::string                      getType() const override;
    size_t                           getDimensionCount() const override;
    CADacomb::SceneGraph::PortGender getGender() const override;
    size_t                           getMaxAttachments() const override;
    size_t                           getMaxLinks() const override;
    glm::dmat4                       portToMatrix(const std::vector<double>& parameters) const override;
};

MockNodePort::MockNodePort() {}

MockNodePort::~MockNodePort() {}

std::string MockNodePort::getClassName() const
{
    return "MockNodePort";
}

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

glm::dmat4 MockNodePort::portToMatrix(const std::vector<double>&) const
{
    return glm::dmat4(1.0);
}

TEST_CASE("SceneNode/DefaultConstructionAndSetters")
{
    CADacomb::SceneGraph::SceneNode node;
    CHECK_FALSE(node.getId().isEmpty());
    CHECK(node.getPorts().empty());

    CADacomb::GUID customId = CADacomb::GUID::random();
    node.setId(customId);
    CHECK(node.getId() == customId);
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

TEST_CASE("SceneNode/JsonRoundTrip")
{
    CADacomb::SceneGraph::SceneNode node;
    CADacomb::GUID                  nodeId = CADacomb::GUID::random();
    node.setId(nodeId);

    std::unique_ptr<CADacomb::SceneGraph::OriginPort> origin   = std::make_unique<CADacomb::SceneGraph::OriginPort>();
    CADacomb::GUID                                    originId = origin->getId();
    node.addPort(std::move(origin));

    std::unique_ptr<CADacomb::SceneGraph::FixedPort> fixed   = std::make_unique<CADacomb::SceneGraph::FixedPort>();
    CADacomb::GUID                                   fixedId = fixed->getId();
    glm::dmat4                                       offset  = glm::translate(glm::dmat4(1.0), glm::dvec3(1.0, 2.0, 3.0));
    fixed->setTransformation(offset);
    node.addPort(std::move(fixed));

    CADacomb::SceneGraph::PortFactory                portFactory;
    std::unique_ptr<CADacomb::SceneGraph::SceneNode> loaded = CADacomb::SceneGraph::SceneNode::fromJson(node.toJson(), portFactory);

    REQUIRE(loaded != nullptr);
    CHECK(loaded->getId() == nodeId);
    REQUIRE(loaded->getPorts().size() == 2);
    CHECK(loaded->getPorts()[0]->getId() == originId);
    CHECK(loaded->getPorts()[1]->getId() == fixedId);
    CHECK(loaded->getPorts()[1]->portToMatrix({}) == offset);
}
#endif
