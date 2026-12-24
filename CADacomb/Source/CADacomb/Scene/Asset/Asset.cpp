#include "Asset.h"

#include "CADacomb/Scene/SceneGraph/Port/BasePort.h"
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"
#include "CADacomb/Scene/SceneGraph/PortConnection.h"
#include "CADacomb/Scene/SceneGraph/SceneGraph.h"
#include "CADacomb/Scene/SceneGraph/SceneNode.h"
#include <cassert>
#include <stdexcept>

namespace CADacomb::Scene
{
    Asset::Asset()
      : id(GUID::random())
    {
    }

    Asset::~Asset() {}

    std::vector<std::unique_ptr<SceneGraph::Port>> Asset::createPorts() const
    {
        std::vector<std::unique_ptr<SceneGraph::Port>> ports;

        std::unique_ptr<SceneGraph::OriginPort> originPort = std::make_unique<SceneGraph::OriginPort>();
        originPort->setName("Origin");
        ports.push_back(std::move(originPort));

        std::unique_ptr<SceneGraph::BasePort> childrenPort = std::make_unique<SceneGraph::BasePort>();
        childrenPort->setName("Children");
        ports.push_back(std::move(childrenPort));

        return ports;
    }

    bool Asset::canConnect(const SceneGraph::PortConnection&, const Asset&) const
    {
        return true;
    }

    void Asset::onConnect(const SceneGraph::PortConnection&) {}

    void Asset::onDisconnect(const SceneGraph::PortConnection&) {}

    glm::dmat4 Asset::getWorldTransform() const
    {
        std::shared_ptr<const SceneGraph::SceneGraph> locked = sceneGraph.lock();
        if (locked == nullptr)
        {
            return glm::dmat4(1.0);
        }

        return locked->getWorldTransform(id);
    }

    std::weak_ptr<const SceneGraph::SceneNode> Asset::getSceneNode() const
    {
        std::shared_ptr<const SceneGraph::SceneGraph> locked = sceneGraph.lock();
        if (locked == nullptr)
        {
            return std::weak_ptr<const SceneGraph::SceneNode>();
        }

        return locked->getNode(id);
    }

    nlohmann::json Asset::toJson(ResourceStore&) const
    {
        nlohmann::json json;
        json["Version"] = 1;
        json["Type"]    = getType();
        json["Id"]      = id.toString();
        json["Name"]    = name;
        return json;
    }

    void Asset::fromJson(const nlohmann::json& json, const ResourceStore&)
    {
        assert(json.at("Version").get<int>() == 1);

        id   = GUID(json.at("Id").get<std::string>());
        name = json.at("Name").get<std::string>();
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
}

#ifdef ISTESTPROJECT
#include "CADacomb/Core/Binary/Storage/MemoryResourceStore.h"
#include <cassert>

#include <cassert>
#include <catch2/catch_test_macros.hpp>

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

TEST_CASE("Asset/DefaultsAndUnregisteredQueries")
{
    MockSceneAsset asset;

    CHECK_FALSE(asset.getId().isEmpty());
    CHECK(asset.getName() == "Asset");
    CHECK(asset.getType() == "MockAsset");
    CHECK(asset.getSceneGraph().expired());
    CHECK(asset.getSceneNode().expired());
    CHECK(asset.getWorldTransform() == glm::dmat4(1.0));

    std::vector<std::unique_ptr<CADacomb::SceneGraph::Port>> defaultPorts = asset.createPorts();
    REQUIRE(defaultPorts.size() == 2);
    CHECK(defaultPorts[0]->getName() == "Origin");
    CHECK(defaultPorts[0]->getType() == "Base");
    CHECK(defaultPorts[0]->getGender() == CADacomb::SceneGraph::PortGender::Male);
    CHECK(defaultPorts[1]->getName() == "Children");
    CHECK(defaultPorts[1]->getType() == "Base");
    CHECK(defaultPorts[1]->getGender() == CADacomb::SceneGraph::PortGender::Female);
}

TEST_CASE("Asset/SettersHooksAndJsonRoundTrip")
{
    MockSceneAsset asset;
    CADacomb::GUID customId = CADacomb::GUID::random();

    asset.setId(customId);
    asset.setName("Bracket");

    CHECK(asset.getId() == customId);
    CHECK(asset.getName() == "Bracket");

    CADacomb::SceneGraph::PortConnection dummyConnection;
    asset.onConnect(dummyConnection);
    asset.onDisconnect(dummyConnection);

    CADacomb::MemoryResourceStore store;
    nlohmann::json                json = asset.toJson(store);
    MockSceneAsset                loaded;
    loaded.fromJson(json, store);

    CHECK(json.at("Version").get<int>() == 1);
    CHECK(json.at("Type").get<std::string>() == "MockAsset");
    CHECK(loaded.getId() == customId);
    CHECK(loaded.getName() == "Bracket");
}
#endif
