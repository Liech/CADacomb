#include "AssetRegistry.h"

#include <algorithm>
#include <stdexcept>

namespace CADacomb::Scene
{
    AssetRegistry::AssetRegistry()
      : sceneGraph(std::make_shared<SceneGraph::SceneGraph>())
    {
    }

    AssetRegistry::~AssetRegistry() {}

    std::weak_ptr<const SceneGraph::SceneGraph> AssetRegistry::getSceneGraph() const
    {
        return sceneGraph;
    }

    void AssetRegistry::addAsset(std::unique_ptr<Asset> asset)
    {
        asset->setSceneGraph(sceneGraph);

        std::unique_ptr<SceneGraph::SceneNode> node = std::make_unique<SceneGraph::SceneNode>();
        node->setId(asset->getId());

        std::vector<std::unique_ptr<SceneGraph::Port>> ports = asset->createPorts();
        for (std::unique_ptr<SceneGraph::Port>& port : ports)
        {
            node->addPort(std::move(port));
        }

        sceneGraph->addNode(std::move(node));
        assets.push_back(std::shared_ptr<Asset>(std::move(asset)));
    }

    bool AssetRegistry::removeAsset(const GUID& assetId)
    {
        std::shared_ptr<Asset> targetAsset = getAsset(assetId).lock();
        if (targetAsset == nullptr)
        {
            return false;
        }

        std::vector<SceneGraph::PortConnection> affectedConnections;
        for (const std::shared_ptr<SceneGraph::PortConnection>& connection : sceneGraph->getConnections())
        {
            if (connection->getParentNodeId() == assetId || connection->getChildNodeId() == assetId)
            {
                affectedConnections.push_back(*connection);
            }
        }

        sceneGraph->removeNode(assetId);

        for (const SceneGraph::PortConnection& connection : affectedConnections)
        {
            notifyDisconnected(connection);
        }

        targetAsset->setSceneGraph(std::weak_ptr<const SceneGraph::SceneGraph>());
        std::erase_if(assets, [&assetId](const std::shared_ptr<Asset>& asset) { return asset->getId() == assetId; });
        return true;
    }

    std::weak_ptr<Asset> AssetRegistry::getAsset(const GUID& assetId)
    {
        for (const std::shared_ptr<Asset>& asset : assets)
        {
            if (asset->getId() == assetId)
            {
                return asset;
            }
        }
        return std::weak_ptr<Asset>();
    }

    std::weak_ptr<const Asset> AssetRegistry::getAsset(const GUID& assetId) const
    {
        for (const std::shared_ptr<Asset>& asset : assets)
        {
            if (asset->getId() == assetId)
            {
                return asset;
            }
        }
        return std::weak_ptr<const Asset>();
    }

    const std::vector<std::shared_ptr<Asset>>& AssetRegistry::getAssets() const
    {
        return assets;
    }

    bool AssetRegistry::addPort(const GUID& assetId, std::unique_ptr<SceneGraph::Port> port)
    {
        if (getAsset(assetId).expired())
        {
            return false;
        }

        std::shared_ptr<SceneGraph::SceneNode> node = sceneGraph->getNode(assetId).lock();
        if (node == nullptr)
        {
            return false;
        }

        node->addPort(std::move(port));
        return true;
    }

    bool AssetRegistry::removePort(const GUID& assetId, const GUID& portId)
    {
        if (getAsset(assetId).expired())
        {
            return false;
        }

        std::shared_ptr<SceneGraph::SceneNode> node = sceneGraph->getNode(assetId).lock();
        if (node == nullptr || node->getPort(portId).expired())
        {
            return false;
        }

        std::vector<GUID> connectionIds;
        for (const std::shared_ptr<SceneGraph::PortConnection>& connection : sceneGraph->getConnections())
        {
            if ((connection->getParentNodeId() == assetId && connection->getParentPortId() == portId) || (connection->getChildNodeId() == assetId && connection->getChildPortId() == portId))
            {
                connectionIds.push_back(connection->getId());
            }
        }

        for (const GUID& connectionId : connectionIds)
        {
            disconnect(connectionId);
        }

        return node->removePort(portId);
    }

    bool AssetRegistry::canConnect(const SceneGraph::PortConnection& connection) const
    {
        return sceneGraph->canConnect(connection);
    }

    bool AssetRegistry::connect(const SceneGraph::PortConnection& connection)
    {
        if (!sceneGraph->connect(connection))
        {
            return false;
        }

        notifyConnected(connection);
        return true;
    }

    bool AssetRegistry::disconnect(const GUID& connectionId)
    {
        std::shared_ptr<const SceneGraph::PortConnection> existing = sceneGraph->getConnection(connectionId).lock();
        if (existing == nullptr)
        {
            return false;
        }

        SceneGraph::PortConnection connectionCopy = *existing;
        if (!sceneGraph->disconnect(connectionId))
        {
            return false;
        }

        notifyDisconnected(connectionCopy);
        return true;
    }

    bool AssetRegistry::updateConnectionParameters(const GUID& connectionId, const std::vector<double>& parentParameters, const std::vector<double>& childParameters)
    {
        std::shared_ptr<SceneGraph::PortConnection> connection = sceneGraph->getConnection(connectionId).lock();
        if (connection == nullptr)
        {
            return false;
        }

        std::shared_ptr<const SceneGraph::SceneNode> parentNode = sceneGraph->getNode(connection->getParentNodeId()).lock();
        std::shared_ptr<const SceneGraph::SceneNode> childNode  = sceneGraph->getNode(connection->getChildNodeId()).lock();
        if (parentNode == nullptr || childNode == nullptr)
        {
            return false;
        }

        std::shared_ptr<const SceneGraph::Port> parentPort = parentNode->getPort(connection->getParentPortId()).lock();
        std::shared_ptr<const SceneGraph::Port> childPort  = childNode->getPort(connection->getChildPortId()).lock();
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
        return true;
    }

    nlohmann::json AssetRegistry::toJson() const
    {
        nlohmann::json json;
        json["Version"]    = 1;
        json["SceneGraph"] = sceneGraph->toJson();

        nlohmann::json assetsJson = nlohmann::json::array();
        for (const std::shared_ptr<Asset>& asset : assets)
        {
            assetsJson.push_back(asset->toJson());
        }
        json["Assets"] = assetsJson;

        return json;
    }

    void AssetRegistry::fromJson(const nlohmann::json& json, const AssetFactory& assetFactory, const SceneGraph::PortFactory& portFactory)
    {
        int version = json.at("Version").get<int>();
        if (version != 1)
        {
            throw std::runtime_error("Unsupported AssetRegistry version");
        }

        for (const std::shared_ptr<Asset>& existingAsset : assets)
        {
            existingAsset->setSceneGraph(std::weak_ptr<const SceneGraph::SceneGraph>());
        }
        assets.clear();

        sceneGraph->fromJson(json.at("SceneGraph"), portFactory);

        const nlohmann::json& assetsJson = json.at("Assets");
        for (const nlohmann::json& assetJson : assetsJson)
        {
            std::shared_ptr<Asset> loadedAsset = std::shared_ptr<Asset>(assetFactory.fromJson(assetJson));
            loadedAsset->setSceneGraph(sceneGraph);
            assets.push_back(loadedAsset);
        }
    }

    void AssetRegistry::notifyConnected(const SceneGraph::PortConnection& connection)
    {
        std::shared_ptr<Asset> parentAsset = getAsset(connection.getParentNodeId()).lock();
        if (parentAsset != nullptr)
        {
            parentAsset->onConnect(connection);
        }

        std::shared_ptr<Asset> childAsset = getAsset(connection.getChildNodeId()).lock();
        if (childAsset != nullptr)
        {
            childAsset->onConnect(connection);
        }
    }

    void AssetRegistry::notifyDisconnected(const SceneGraph::PortConnection& connection)
    {
        std::shared_ptr<Asset> parentAsset = getAsset(connection.getParentNodeId()).lock();
        if (parentAsset != nullptr)
        {
            parentAsset->onDisconnect(connection);
        }

        std::shared_ptr<Asset> childAsset = getAsset(connection.getChildNodeId()).lock();
        if (childAsset != nullptr)
        {
            childAsset->onDisconnect(connection);
        }
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Scene/SceneGraph/Port/FixedPort.h"
#include "CADacomb/Scene/SceneGraph/Port/MatrixPort.h"

#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

class TrackedAsset : public CADacomb::Scene::Asset
{
  public:
    TrackedAsset();
    TrackedAsset(const std::string& name);
    virtual ~TrackedAsset();

    std::string getType() const override;
    void        onConnect(const CADacomb::SceneGraph::PortConnection& connection) override;
    void        onDisconnect(const CADacomb::SceneGraph::PortConnection& connection) override;

    int                   getConnectCount() const;
    int                   getDisconnectCount() const;
    const CADacomb::GUID& getLastConnectionId() const;

  private:
    int            connectCount    = 0;
    int            disconnectCount = 0;
    CADacomb::GUID lastConnectionId;
};

TrackedAsset::TrackedAsset() {}

TrackedAsset::TrackedAsset(const std::string& name)
{
    setName(name);
}

TrackedAsset::~TrackedAsset() {}

std::string TrackedAsset::getType() const
{
    return "Tracked";
}

void TrackedAsset::onConnect(const CADacomb::SceneGraph::PortConnection& connection)
{
    connectCount++;
    lastConnectionId = connection.getId();
}

void TrackedAsset::onDisconnect(const CADacomb::SceneGraph::PortConnection& connection)
{
    disconnectCount++;
    lastConnectionId = connection.getId();
}

int TrackedAsset::getConnectCount() const
{
    return connectCount;
}

int TrackedAsset::getDisconnectCount() const
{
    return disconnectCount;
}

const CADacomb::GUID& TrackedAsset::getLastConnectionId() const
{
    return lastConnectionId;
}

TEST_CASE("AssetRegistry/AddAssetCreatesMatchingNodeWithoutAutoConnect")
{
    CADacomb::Scene::AssetRegistry registry;

    std::unique_ptr<TrackedAsset> asset   = std::make_unique<TrackedAsset>("Cube");
    CADacomb::GUID                assetId = asset->getId();
    registry.addAsset(std::move(asset));

    CHECK(registry.getAssets().size() == 1);

    std::shared_ptr<TrackedAsset> storedAsset = std::dynamic_pointer_cast<TrackedAsset>(registry.getAsset(assetId).lock());
    REQUIRE(storedAsset != nullptr);
    CHECK(storedAsset->getConnectCount() == 0);
    CHECK(storedAsset->getName() == "Cube");

    std::shared_ptr<const CADacomb::SceneGraph::SceneGraph> graph = registry.getSceneGraph().lock();
    REQUIRE(graph != nullptr);
    CHECK(graph->getConnections().empty());

    std::shared_ptr<const CADacomb::SceneGraph::SceneNode> node = storedAsset->getSceneNode().lock();
    REQUIRE(node != nullptr);
    CHECK(node->getId() == assetId);
    REQUIRE(node->getPorts().size() == 1);
    CHECK(node->getPorts()[0]->getName() == "OriginPort");
}

TEST_CASE("AssetRegistry/ExplicitConnectAndUpdateConnectionParameters")
{
    CADacomb::Scene::AssetRegistry                          registry;
    std::shared_ptr<const CADacomb::SceneGraph::SceneGraph> graph            = registry.getSceneGraph().lock();
    std::shared_ptr<const CADacomb::SceneGraph::SceneNode>  root             = graph->getRootNode().lock();
    CADacomb::GUID                                          rootMatrixPortId = root->getPorts()[0]->getId();

    std::unique_ptr<TrackedAsset> asset   = std::make_unique<TrackedAsset>("Mesh");
    CADacomb::GUID                assetId = asset->getId();
    registry.addAsset(std::move(asset));

    std::shared_ptr<TrackedAsset> storedAsset  = std::dynamic_pointer_cast<TrackedAsset>(registry.getAsset(assetId).lock());
    CADacomb::GUID                originPortId = storedAsset->getSceneNode().lock()->getPorts()[0]->getId();

    glm::dmat4                           initialTransform = glm::translate(glm::dmat4(1.0), glm::dvec3(1.0, 2.0, 3.0));
    CADacomb::SceneGraph::PortConnection conn;
    conn.setParentNodeId(root->getId());
    conn.setParentPortId(rootMatrixPortId);
    conn.setParentParameters(CADacomb::SceneGraph::MatrixPort::toParameters(initialTransform));
    conn.setChildNodeId(assetId);
    conn.setChildPortId(originPortId);

    REQUIRE(registry.canConnect(conn));
    REQUIRE(registry.connect(conn));
    CHECK(storedAsset->getConnectCount() == 1);
    CHECK(storedAsset->getWorldTransform() == initialTransform);

    glm::dmat4 updatedTransform = glm::translate(glm::dmat4(1.0), glm::dvec3(8.0, 9.0, 10.0));
    CHECK_FALSE(registry.updateConnectionParameters(conn.getId(), { 1.0 }, {}));
    CHECK_FALSE(registry.updateConnectionParameters(conn.getId(), CADacomb::SceneGraph::MatrixPort::toParameters(updatedTransform), { 1.0 }));
    CHECK(registry.updateConnectionParameters(conn.getId(), CADacomb::SceneGraph::MatrixPort::toParameters(updatedTransform), {}));
    CHECK(storedAsset->getWorldTransform() == updatedTransform);
}

TEST_CASE("AssetRegistry/DynamicPortsAndLifecycleNotifications")
{
    CADacomb::Scene::AssetRegistry                          registry;
    std::shared_ptr<const CADacomb::SceneGraph::SceneGraph> graph            = registry.getSceneGraph().lock();
    std::shared_ptr<const CADacomb::SceneGraph::SceneNode>  root             = graph->getRootNode().lock();
    CADacomb::GUID                                          rootMatrixPortId = root->getPorts()[0]->getId();

    std::unique_ptr<TrackedAsset> parent   = std::make_unique<TrackedAsset>("Parent");
    CADacomb::GUID                parentId = parent->getId();
    registry.addAsset(std::move(parent));

    std::unique_ptr<TrackedAsset> child   = std::make_unique<TrackedAsset>("Child");
    CADacomb::GUID                childId = child->getId();
    registry.addAsset(std::move(child));

    std::shared_ptr<TrackedAsset> parentAsset = std::dynamic_pointer_cast<TrackedAsset>(registry.getAsset(parentId).lock());
    std::shared_ptr<TrackedAsset> childAsset  = std::dynamic_pointer_cast<TrackedAsset>(registry.getAsset(childId).lock());

    std::unique_ptr<CADacomb::SceneGraph::FixedPort> mountPort   = std::make_unique<CADacomb::SceneGraph::FixedPort>();
    CADacomb::GUID                                   mountPortId = mountPort->getId();
    glm::dmat4                                       mountOffset = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 5.0, 0.0));
    mountPort->setTransformation(mountOffset);

    CHECK_FALSE(registry.addPort(root->getId(), std::make_unique<CADacomb::SceneGraph::FixedPort>()));
    REQUIRE(registry.addPort(parentId, std::move(mountPort)));

    CADacomb::GUID parentOriginId = parentAsset->getSceneNode().lock()->getPorts()[0]->getId();
    CADacomb::GUID childOriginId  = childAsset->getSceneNode().lock()->getPorts()[0]->getId();

    glm::dmat4                           parentTransform = glm::translate(glm::dmat4(1.0), glm::dvec3(2.0, 0.0, 0.0));
    CADacomb::SceneGraph::PortConnection rootToParent;
    rootToParent.setParentNodeId(root->getId());
    rootToParent.setParentPortId(rootMatrixPortId);
    rootToParent.setParentParameters(CADacomb::SceneGraph::MatrixPort::toParameters(parentTransform));
    rootToParent.setChildNodeId(parentId);
    rootToParent.setChildPortId(parentOriginId);
    REQUIRE(registry.connect(rootToParent));

    CADacomb::SceneGraph::PortConnection parentToChild;
    parentToChild.setParentNodeId(parentId);
    parentToChild.setParentPortId(mountPortId);
    parentToChild.setChildNodeId(childId);
    parentToChild.setChildPortId(childOriginId);
    REQUIRE(registry.connect(parentToChild));

    CHECK(parentAsset->getConnectCount() == 2);
    CHECK(childAsset->getConnectCount() == 1);
    CHECK(childAsset->getWorldTransform() == parentTransform * mountOffset);

    CHECK(registry.removePort(parentId, mountPortId));
    CHECK(parentAsset->getDisconnectCount() == 1);
    CHECK(childAsset->getDisconnectCount() == 1);
    CHECK(childAsset->getWorldTransform() == glm::dmat4(1.0));

    CHECK(registry.removeAsset(parentId));
    CHECK(parentAsset->getDisconnectCount() == 2);
    CHECK(parentAsset->getSceneGraph().expired());
    CHECK(registry.getAsset(parentId).expired());
    CHECK(graph->getNode(parentId).expired());
}

TEST_CASE("AssetRegistry/JsonRoundTrip")
{
    CADacomb::Scene::AssetRegistry                          registry;
    std::shared_ptr<const CADacomb::SceneGraph::SceneGraph> graph            = registry.getSceneGraph().lock();
    std::shared_ptr<const CADacomb::SceneGraph::SceneNode>  root             = graph->getRootNode().lock();
    CADacomb::GUID                                          rootId           = root->getId();
    CADacomb::GUID                                          rootMatrixPortId = root->getPorts()[0]->getId();

    std::unique_ptr<TrackedAsset> parent   = std::make_unique<TrackedAsset>("ParentPart");
    CADacomb::GUID                parentId = parent->getId();
    registry.addAsset(std::move(parent));

    std::unique_ptr<TrackedAsset> child   = std::make_unique<TrackedAsset>("ChildPart");
    CADacomb::GUID                childId = child->getId();
    registry.addAsset(std::move(child));

    std::unique_ptr<CADacomb::SceneGraph::FixedPort> mountPort   = std::make_unique<CADacomb::SceneGraph::FixedPort>();
    CADacomb::GUID                                   mountPortId = mountPort->getId();
    glm::dmat4                                       mountOffset = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 4.0, 0.0));
    mountPort->setTransformation(mountOffset);
    REQUIRE(registry.addPort(parentId, std::move(mountPort)));

    CADacomb::GUID parentOriginId = registry.getAsset(parentId).lock()->getSceneNode().lock()->getPorts()[0]->getId();
    CADacomb::GUID childOriginId  = registry.getAsset(childId).lock()->getSceneNode().lock()->getPorts()[0]->getId();

    glm::dmat4                           parentTransform = glm::translate(glm::dmat4(1.0), glm::dvec3(3.0, 0.0, 0.0));
    CADacomb::SceneGraph::PortConnection rootToParent;
    rootToParent.setParentNodeId(rootId);
    rootToParent.setParentPortId(rootMatrixPortId);
    rootToParent.setParentParameters(CADacomb::SceneGraph::MatrixPort::toParameters(parentTransform));
    rootToParent.setChildNodeId(parentId);
    rootToParent.setChildPortId(parentOriginId);
    REQUIRE(registry.connect(rootToParent));

    CADacomb::SceneGraph::PortConnection parentToChild;
    parentToChild.setParentNodeId(parentId);
    parentToChild.setParentPortId(mountPortId);
    parentToChild.setChildNodeId(childId);
    parentToChild.setChildPortId(childOriginId);
    REQUIRE(registry.connect(parentToChild));

    CADacomb::SceneGraph::PortConnection logicalLink;
    logicalLink.setMode(CADacomb::SceneGraph::ConnectionMode::Link);
    logicalLink.setParentNodeId(rootId);
    logicalLink.setParentPortId(rootMatrixPortId);
    logicalLink.setParentParameters(root->getPorts()[0]->getDefaultParameters());
    logicalLink.setChildNodeId(childId);
    logicalLink.setChildPortId(childOriginId);
    REQUIRE(registry.connect(logicalLink));

    nlohmann::json                json = registry.toJson();
    CADacomb::Scene::AssetFactory assetFactory;
    assetFactory.registerAsset("Tracked", []() { return std::make_unique<TrackedAsset>(); });
    CADacomb::SceneGraph::PortFactory portFactory;
    CADacomb::Scene::AssetRegistry    loaded;
    loaded.fromJson(json, assetFactory, portFactory);

    CHECK(loaded.getAssets().size() == 2);
    std::shared_ptr<CADacomb::Scene::Asset> loadedParent = loaded.getAsset(parentId).lock();
    std::shared_ptr<CADacomb::Scene::Asset> loadedChild  = loaded.getAsset(childId).lock();
    REQUIRE(loadedParent != nullptr);
    REQUIRE(loadedChild != nullptr);
    CHECK(loadedParent->getName() == "ParentPart");
    CHECK(loadedChild->getName() == "ChildPart");
    CHECK(loadedParent->getWorldTransform() == parentTransform);
    CHECK(loadedChild->getWorldTransform() == parentTransform * mountOffset);
    CHECK(loaded.getSceneGraph().lock()->getConnections().size() == 3);
}
#endif
