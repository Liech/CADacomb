#include "UndoSnapshot.h"

#include "CADacomb/Core/Binary/Storage/MemoryResourceStore.h"
#include "CADacomb/Scene/Asset/Asset.h"
#include "CADacomb/Scene/Asset/AssetFactory.h"
#include "CADacomb/Scene/Asset/AssetRegistry.h"
#include "CADacomb/Scene/SceneGraph/SceneGraph.h"

#include <cassert>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

namespace CADacomb::Scene
{
    UndoSnapshot::UndoSnapshot()
      : assetsJson(nlohmann::json::array())
      , resourceStore(std::make_shared<MemoryResourceStore>())
    {
    }

    UndoSnapshot::UndoSnapshot(nlohmann::json sceneGraphJson, nlohmann::json assetsJson, std::shared_ptr<const MemoryResourceStore> resourceStore)
      : sceneGraphJson(std::move(sceneGraphJson))
      , assetsJson(std::move(assetsJson))
      , resourceStore(std::move(resourceStore))
      , jsonByteSize(this->sceneGraphJson.dump().size() + this->assetsJson.dump().size())
      , empty(false)
    {
    }

    UndoSnapshot::~UndoSnapshot() {}

    UndoSnapshot UndoSnapshot::capture(const AssetRegistry& registry, const SceneGraph::SceneGraph& graph, const std::vector<GUID>& assetIds)
    {
        nlohmann::json stateJson;
        stateJson["Version"]    = 1;
        stateJson["SceneGraph"] = graph.toJson();

        nlohmann::json assetIdsJson = nlohmann::json::array();
        for (const std::shared_ptr<Asset>& asset : registry.getAssets())
        {
            assetIdsJson.push_back(asset->getId().toString());
        }
        stateJson["AssetIds"] = assetIdsJson;

        nlohmann::json                       assetsJson    = nlohmann::json::array();
        std::shared_ptr<MemoryResourceStore> resourceStore = std::make_shared<MemoryResourceStore>();

        std::set<GUID> seenIds;
        for (const GUID& assetId : assetIds)
        {
            if (!seenIds.insert(assetId).second)
            {
                continue;
            }

            std::shared_ptr<const Asset> targetAsset = registry.getAsset(assetId).lock();
            if (targetAsset == nullptr)
            {
                throw std::runtime_error("Cannot create UndoSnapshot for unknown asset: " + assetId.toString());
            }

            assetsJson.push_back(targetAsset->toJson(*resourceStore));
        }

        return UndoSnapshot(std::move(stateJson), std::move(assetsJson), resourceStore);
    }

    UndoSnapshot UndoSnapshot::captureFull(const AssetRegistry& registry, const SceneGraph::SceneGraph& graph)
    {
        std::vector<GUID> allIds;
        allIds.reserve(registry.getAssets().size());
        for (const std::shared_ptr<Asset>& asset : registry.getAssets())
        {
            allIds.push_back(asset->getId());
        }
        return capture(registry, graph, allIds);
    }

    void UndoSnapshot::restore(AssetRegistry& registry, const std::shared_ptr<SceneGraph::SceneGraph>& graph) const
    {
        if (empty)
        {
            throw std::runtime_error("Cannot restore empty UndoSnapshot");
        }

        assert(sceneGraphJson.at("Version").get<int>() == 1);

        std::map<GUID, std::shared_ptr<Asset>> restoredAssetMap;
        for (const nlohmann::json& assetJson : assetsJson)
        {
            std::shared_ptr<Asset> loadedAsset     = std::shared_ptr<Asset>(AssetFactory::instance().fromJson(assetJson, *resourceStore));
            restoredAssetMap[loadedAsset->getId()] = std::move(loadedAsset);
        }

        std::map<GUID, std::shared_ptr<Asset>> existingAssetMap;
        for (const std::shared_ptr<Asset>& existingAsset : registry.getAssets())
        {
            existingAssetMap[existingAsset->getId()] = existingAsset;
        }

        std::vector<std::shared_ptr<Asset>> newAssets;
        std::set<Asset*>                    retainedPointers;
        for (const nlohmann::json& assetIdJson : sceneGraphJson.at("AssetIds"))
        {
            GUID                                                   assetId(assetIdJson.get<std::string>());
            std::shared_ptr<Asset>                                 chosenAsset;
            std::map<GUID, std::shared_ptr<Asset>>::const_iterator itRestored = restoredAssetMap.find(assetId);
            if (itRestored != restoredAssetMap.end())
            {
                chosenAsset = itRestored->second;
            }
            else
            {
                std::map<GUID, std::shared_ptr<Asset>>::const_iterator itExisting = existingAssetMap.find(assetId);
                if (itExisting == existingAssetMap.end())
                {
                    throw std::runtime_error("Missing asset during UndoSnapshot restore: " + assetId.toString());
                }
                chosenAsset = itExisting->second;
            }

            retainedPointers.insert(chosenAsset.get());
            newAssets.push_back(std::move(chosenAsset));
        }

        for (const std::shared_ptr<Asset>& existingAsset : registry.getAssets())
        {
            if (retainedPointers.find(existingAsset.get()) == retainedPointers.end())
            {
                existingAsset->setSceneGraph(std::weak_ptr<const SceneGraph::SceneGraph>());
            }
        }

        registry.clear();
        for (const std::shared_ptr<Asset>& asset : newAssets)
        {
            asset->setSceneGraph(graph);
            registry.addAsset(asset);
        }

        graph->fromJson(sceneGraphJson.at("SceneGraph"));
    }

    bool UndoSnapshot::isEmpty() const
    {
        return empty;
    }

    size_t UndoSnapshot::getAssetCount() const
    {
        return assetsJson.size();
    }

    size_t UndoSnapshot::getSizeInBytes() const
    {
        return sizeof(UndoSnapshot) + jsonByteSize + resourceStore->getSizeInBytes();
    }

    const nlohmann::json& UndoSnapshot::getSceneGraphJson() const
    {
        return sceneGraphJson;
    }

    const nlohmann::json& UndoSnapshot::getAssetsJson() const
    {
        return assetsJson;
    }

    const MemoryResourceStore& UndoSnapshot::getResourceStore() const
    {
        return *resourceStore;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Scene/Asset/RootAsset.h"
#include "CADacomb/Scene/SceneGraph/Port/FixedPort.h"
#include "CADacomb/Scene/SceneGraph/Port/OriginPort.h"
#include "CADacomb/Scene/SceneGraph/PortConnection.h"

#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

class UndoTestAsset : public CADacomb::Scene::Asset
{
  public:
    UndoTestAsset();
    UndoTestAsset(const std::string& name);
    virtual ~UndoTestAsset();

    std::string    getType() const override;
    nlohmann::json toJson(CADacomb::ResourceStore& resourceStore) const override;
    void           fromJson(const nlohmann::json& json, const CADacomb::ResourceStore& resourceStore) override;

    const std::vector<uint8_t>& getPayload() const;
    void                        setPayload(const std::vector<uint8_t>& payload);

  private:
    std::vector<uint8_t> payload;
};

UndoTestAsset::UndoTestAsset()
{
    auto originPort = std::make_shared<CADacomb::SceneGraph::OriginPort>();
    originPort->setName("Origin");
    addPort(originPort);
}

UndoTestAsset::UndoTestAsset(const std::string& name)
{
    setName(name);
    auto originPort = std::make_shared<CADacomb::SceneGraph::OriginPort>();
    originPort->setName("Origin");
    addPort(originPort);
}

UndoTestAsset::~UndoTestAsset() {}

std::string UndoTestAsset::getType() const
{
    return "UndoTest";
}

nlohmann::json UndoTestAsset::toJson(CADacomb::ResourceStore& resourceStore) const
{
    nlohmann::json json = Asset::toJson(resourceStore);
    std::string    key  = getId().toString() + ".bin";
    json["ResourceKey"] = resourceStore.write(key, payload);
    return json;
}

void UndoTestAsset::fromJson(const nlohmann::json& json, const CADacomb::ResourceStore& resourceStore)
{
    Asset::fromJson(json, resourceStore);
    std::string key = json.at("ResourceKey").get<std::string>();
    payload         = resourceStore.read(key);
}

const std::vector<uint8_t>& UndoTestAsset::getPayload() const
{
    return payload;
}

void UndoTestAsset::setPayload(const std::vector<uint8_t>& payload)
{
    this->payload = payload;
}

TEST_CASE("UndoSnapshot/DefaultEmptyState")
{
    CADacomb::Scene::UndoSnapshot snapshot;
    CHECK(snapshot.isEmpty());
    CHECK(snapshot.getAssetCount() == 0);
    CHECK(snapshot.getSizeInBytes() == sizeof(CADacomb::Scene::UndoSnapshot));
}

TEST_CASE("UndoSnapshot/ConstructedImmutableState")
{
    nlohmann::json graphJson = {
        { "Version",                                      1 },
        {    "Root", "00000000-0000-0000-0000-000000000001" }
    };
    nlohmann::json                                 assetsJson = nlohmann::json::array({
      { { "Version", 1 }, { "Type", "UndoTest" } }
    });
    std::shared_ptr<CADacomb::MemoryResourceStore> store      = std::make_shared<CADacomb::MemoryResourceStore>();
    std::vector<uint8_t>                           blob       = { 0x10, 0x20, 0x30, 0x40 };
    store->write("blob.bin", blob);

    CADacomb::Scene::UndoSnapshot snapshot(graphJson, assetsJson, store);
    CHECK_FALSE(snapshot.isEmpty());
    CHECK(snapshot.getAssetCount() == 1);
    CHECK(snapshot.getSizeInBytes() > sizeof(CADacomb::Scene::UndoSnapshot));
    CHECK(snapshot.getSceneGraphJson() == graphJson);
    CHECK(snapshot.getAssetsJson() == assetsJson);
    CHECK(snapshot.getResourceStore().read("blob.bin") == blob);
}

TEST_CASE("UndoSnapshot/CaptureAndRestoreGraphSingleAndFull")
{
    auto                            graph    = std::make_shared<CADacomb::SceneGraph::SceneGraph>();
    CADacomb::Scene::AssetRegistry& registry = graph->getAssets();

    auto root   = std::make_shared<CADacomb::Scene::RootAsset>();
    auto parent = std::make_shared<UndoTestAsset>("Parent");
    auto child  = std::make_shared<UndoTestAsset>("Child");
    parent->setPayload({ 0xDE, 0xAD, 0xBE, 0xEF });

    auto       mountPort = std::make_shared<CADacomb::SceneGraph::FixedPort>();
    glm::dmat4 mountTf   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 6.0, 0.0));
    mountPort->setTransformation(mountTf);
    parent->addPort(mountPort);

    root->setSceneGraph(graph);
    parent->setSceneGraph(graph);
    child->setSceneGraph(graph);
    registry.addAsset(root);
    registry.addAsset(parent);
    registry.addAsset(child);

    glm::dmat4                           parentTf = glm::translate(glm::dmat4(1.0), glm::dvec3(3.0, 0.0, 0.0));
    CADacomb::SceneGraph::PortConnection rootToParent;
    rootToParent.setParentNodeId(root->getId());
    rootToParent.setParentPortId(root->getPorts()[0]->getId());
    rootToParent.setLocalOffset(parentTf);
    rootToParent.setChildNodeId(parent->getId());
    rootToParent.setChildPortId(parent->getPorts()[0]->getId());
    REQUIRE(graph->connect(rootToParent));

    CADacomb::SceneGraph::PortConnection parentToChild;
    parentToChild.setParentNodeId(parent->getId());
    parentToChild.setParentPortId(mountPort->getId());
    parentToChild.setChildNodeId(child->getId());
    parentToChild.setChildPortId(child->getPorts()[0]->getId());
    REQUIRE(graph->connect(parentToChild));

    CADacomb::Scene::AssetFactory::instance().registerAsset("UndoTest", []() { return std::make_unique<UndoTestAsset>(); });

    // Graph-only snapshot
    CADacomb::Scene::UndoSnapshot graphSnap = CADacomb::Scene::UndoSnapshot::capture(registry, *graph);
    CHECK(graphSnap.getAssetCount() == 0);
    REQUIRE(graph->updateConnectionLocalOffset(rootToParent.getId(), glm::translate(glm::dmat4(1.0), glm::dvec3(20.0, 0.0, 0.0))));
    graphSnap.restore(registry, graph);
    CHECK(parent->getWorldTransform() == parentTf);
    CHECK(registry.getAsset(parent->getId()).lock().get() == parent.get());

    // Single-asset snapshot
    CADacomb::Scene::UndoSnapshot singleSnap = CADacomb::Scene::UndoSnapshot::capture(registry, *graph, { parent->getId() });
    CHECK(singleSnap.getAssetCount() == 1);
    registry.removeAsset(parent->getId());
    graph->disconnectOwner(parent->getId());
    CHECK(child->getWorldTransform() == glm::dmat4(1.0));

    singleSnap.restore(registry, graph);
    auto restoredParent = std::dynamic_pointer_cast<UndoTestAsset>(registry.getAsset(parent->getId()).lock());
    REQUIRE(restoredParent != nullptr);
    CHECK(restoredParent->getPayload() == std::vector<uint8_t>({ 0xDE, 0xAD, 0xBE, 0xEF }));
    CHECK(child->getWorldTransform() == parentTf * mountTf);
    CHECK(registry.getAsset(child->getId()).lock().get() == child.get());

    // Full snapshot & error handling
    CADacomb::Scene::UndoSnapshot fullSnap = CADacomb::Scene::UndoSnapshot::captureFull(registry, *graph);
    CHECK(fullSnap.getAssetCount() == 3);
    auto extra = std::make_shared<UndoTestAsset>("Extra");
    extra->setSceneGraph(graph);
    registry.addAsset(extra);
    fullSnap.restore(registry, graph);
    CHECK(registry.getAssets().size() == 3);
    CHECK_FALSE(registry.hasAsset(extra->getId()));
    CHECK(extra->getSceneGraph().expired());

    CHECK_THROWS_AS(CADacomb::Scene::UndoSnapshot::capture(registry, *graph, { CADacomb::GUID::random() }), std::runtime_error);
    CHECK_THROWS_AS(CADacomb::Scene::UndoSnapshot().restore(registry, graph), std::runtime_error);
}
#endif
