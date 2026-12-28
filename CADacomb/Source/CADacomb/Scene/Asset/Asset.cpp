#include "Asset.h"

#include "CADacomb/Scene/SceneGraph/Port/Port.h"
#include "CADacomb/Scene/SceneGraph/Port/PortFactory.h"
#include "CADacomb/Scene/SceneGraph/SceneGraph.h"

#include <algorithm>
#include <cassert>
#include <utility>

namespace CADacomb::Scene
{
    namespace
    {
        thread_local std::weak_ptr<const SceneGraph::SceneGraph> threadSceneGraphOverride;
    }

    Asset::Asset()
      : id(GUID::random())
    {
    }

    Asset::~Asset() {}

    void Asset::addPort(std::shared_ptr<SceneGraph::Port> port)
    {
        ports.push_back(std::move(port));
    }

    bool Asset::removePort(const GUID& portId)
    {
        size_t removedCount = std::erase_if(ports, [&portId](const std::shared_ptr<SceneGraph::Port>& port) { return port->getId() == portId; });
        return removedCount > 0;
    }

    std::weak_ptr<SceneGraph::Port> Asset::getPort(const GUID& portId)
    {
        for (const std::shared_ptr<SceneGraph::Port>& port : ports)
        {
            if (port->getId() == portId)
            {
                return port;
            }
        }
        return std::weak_ptr<SceneGraph::Port>();
    }

    std::weak_ptr<const SceneGraph::Port> Asset::getPort(const GUID& portId) const
    {
        for (const std::shared_ptr<SceneGraph::Port>& port : ports)
        {
            if (port->getId() == portId)
            {
                return port;
            }
        }
        return std::weak_ptr<const SceneGraph::Port>();
    }

    const std::vector<std::shared_ptr<SceneGraph::Port>>& Asset::getPorts() const
    {
        return ports;
    }

    glm::dmat4 Asset::getWorldTransform() const
    {
        std::shared_ptr<const SceneGraph::SceneGraph> locked = threadSceneGraphOverride.lock();
        if (locked == nullptr)
        {
            locked = sceneGraph.lock();
        }
        if (locked == nullptr)
        {
            return glm::dmat4(1.0);
        }

        return locked->getWorldTransform(id);
    }

    nlohmann::json Asset::toJson(ResourceStore&) const
    {
        nlohmann::json json;
        json["Version"] = 1;
        json["Type"]    = getType();
        json["Id"]      = id.toString();
        json["Name"]    = name;

        nlohmann::json portsJson = nlohmann::json::array();
        for (const std::shared_ptr<SceneGraph::Port>& port : ports)
        {
            portsJson.push_back(port->toJson());
        }
        json["Ports"] = portsJson;

        return json;
    }

    void Asset::fromJson(const nlohmann::json& json, const ResourceStore&)
    {
        assert(json.at("Version").get<int>() == 1);

        id   = GUID(json.at("Id").get<std::string>());
        name = json.at("Name").get<std::string>();

        ports.clear();
        const nlohmann::json& portsJson = json.at("Ports");
        for (const nlohmann::json& portJson : portsJson)
        {
            addPort(SceneGraph::PortFactory::instance().fromJson(portJson));
        }
    }

    void Asset::setId(const GUID& id)
    {
        this->id = id;
    }

    const GUID& Asset::getId() const
    {
        return id;
    }

    void Asset::setName(const std::string& name)
    {
        this->name = name;
    }

    const std::string& Asset::getName() const
    {
        return name;
    }

    void Asset::setSceneGraph(const std::weak_ptr<const SceneGraph::SceneGraph>& sceneGraph)
    {
        this->sceneGraph = sceneGraph;
    }

    std::weak_ptr<const SceneGraph::SceneGraph> Asset::getSceneGraph() const
    {
        return sceneGraph;
    }

    void Asset::setThreadSceneGraphOverride(const std::weak_ptr<const SceneGraph::SceneGraph>& sceneGraph)
    {
        threadSceneGraphOverride = sceneGraph;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Core/Binary/Storage/MemoryResourceStore.h"
#include "CADacomb/Scene/SceneGraph/Port/FixedPort.h"

#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

class MockSceneAsset : public CADacomb::Scene::Asset
{
  public:
    MockSceneAsset();
    virtual ~MockSceneAsset();

    std::string getType() const override;
};

MockSceneAsset::MockSceneAsset() {}

MockSceneAsset::~MockSceneAsset() {}

std::string MockSceneAsset::getType() const
{
    return "MockAsset";
}

TEST_CASE("Asset/DefaultsAndOwnedPorts")
{
    MockSceneAsset asset;

    CHECK_FALSE(asset.getId().isEmpty());
    CHECK(asset.getName() == "Asset");
    CHECK(asset.getType() == "MockAsset");
    CHECK(asset.getSceneGraph().expired());
    CHECK(asset.getWorldTransform() == glm::dmat4(1.0));

    CHECK(asset.getPorts().empty());

    std::shared_ptr<CADacomb::SceneGraph::FixedPort> extraPort   = std::make_shared<CADacomb::SceneGraph::FixedPort>();
    CADacomb::GUID                                   extraPortId = extraPort->getId();
    asset.addPort(extraPort);
    CHECK(asset.getPorts().size() == 1);
    CHECK(asset.getPort(extraPortId).lock() == extraPort);

    CHECK(asset.removePort(extraPortId));
    CHECK(asset.getPorts().empty());
    CHECK(asset.getPort(extraPortId).expired());
    CHECK_FALSE(asset.removePort(CADacomb::GUID::random()));
}

TEST_CASE("Asset/SettersAndJsonRoundTrip")
{
    MockSceneAsset asset;
    CADacomb::GUID customId = CADacomb::GUID::random();

    asset.setId(customId);
    asset.setName("Bracket");

    CHECK(asset.getId() == customId);
    CHECK(asset.getName() == "Bracket");

    std::shared_ptr<CADacomb::SceneGraph::FixedPort> fixedPort   = std::make_shared<CADacomb::SceneGraph::FixedPort>();
    CADacomb::GUID                                   fixedPortId = fixedPort->getId();
    glm::dmat4                                       offset      = glm::translate(glm::dmat4(1.0), glm::dvec3(2.0, 3.0, 4.0));
    fixedPort->setName("Mount");
    fixedPort->setTransformation(offset);
    asset.addPort(fixedPort);

    CADacomb::MemoryResourceStore store;
    nlohmann::json                json = asset.toJson(store);
    MockSceneAsset                loaded;
    loaded.fromJson(json, store);

    CHECK(json.at("Version").get<int>() == 1);
    CHECK(json.at("Type").get<std::string>() == "MockAsset");
    CHECK(loaded.getId() == customId);
    CHECK(loaded.getName() == "Bracket");
    REQUIRE(loaded.getPorts().size() == 1);
    CHECK(loaded.getPorts()[0]->getId() == fixedPortId);
    CHECK(loaded.getPorts()[0]->getName() == "Mount");
    CHECK(loaded.getPorts()[0]->portToMatrix({}) == offset);
}
#endif
