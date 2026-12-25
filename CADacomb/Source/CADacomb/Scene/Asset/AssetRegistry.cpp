#include "AssetRegistry.h"

#include "CADacomb/Core/Binary/Storage/ResourceStore.h"
#include "CADacomb/Scene/Asset/Asset.h"
#include "CADacomb/Scene/Asset/AssetFactory.h"

#include <algorithm>
#include <cassert>
#include <utility>

namespace CADacomb::Scene
{
    AssetRegistry::AssetRegistry() {}

    AssetRegistry::~AssetRegistry() {}

    void AssetRegistry::addAsset(std::shared_ptr<Asset> asset)
    {
        assets.push_back(std::move(asset));
    }

    bool AssetRegistry::removeAsset(const GUID& assetId)
    {
        size_t removedCount = std::erase_if(assets, [&assetId](const std::shared_ptr<Asset>& asset) { return asset->getId() == assetId; });
        return removedCount > 0;
    }

    void AssetRegistry::clear()
    {
        assets.clear();
    }

    bool AssetRegistry::hasAsset(const GUID& assetId) const
    {
        return !getAsset(assetId).expired();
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

    nlohmann::json AssetRegistry::toJson(ResourceStore& resourceStore) const
    {
        nlohmann::json json;
        json["Version"] = 1;

        nlohmann::json assetsJson = nlohmann::json::array();
        for (const std::shared_ptr<Asset>& asset : assets)
        {
            assetsJson.push_back(asset->toJson(resourceStore));
        }
        json["Assets"] = assetsJson;

        return json;
    }

    void AssetRegistry::fromJson(const nlohmann::json& json, const ResourceStore& resourceStore)
    {
        assert(json.at("Version").get<int>() == 1);

        assets.clear();
        for (const nlohmann::json& assetJson : json.at("Assets"))
        {
            assets.push_back(std::shared_ptr<Asset>(AssetFactory::instance().fromJson(assetJson, resourceStore)));
        }
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Core/Binary/Storage/MemoryResourceStore.h"
#include "CADacomb/Scene/Asset/RootAsset.h"
#include "CADacomb/Scene/SceneGraph/Port/FixedPort.h"

#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

class RegistryTestAsset : public CADacomb::Scene::Asset
{
  public:
    RegistryTestAsset();
    RegistryTestAsset(const std::string& name);
    virtual ~RegistryTestAsset();

    std::string    getType() const override;
    nlohmann::json toJson(CADacomb::ResourceStore& resourceStore) const override;
    void           fromJson(const nlohmann::json& json, const CADacomb::ResourceStore& resourceStore) override;

    const std::vector<uint8_t>& getPayload() const;
    void                        setPayload(const std::vector<uint8_t>& payload);

  private:
    std::vector<uint8_t> payload;
};

RegistryTestAsset::RegistryTestAsset() {}

RegistryTestAsset::RegistryTestAsset(const std::string& name)
{
    setName(name);
}

RegistryTestAsset::~RegistryTestAsset() {}

std::string RegistryTestAsset::getType() const
{
    return "RegistryTest";
}

nlohmann::json RegistryTestAsset::toJson(CADacomb::ResourceStore& resourceStore) const
{
    nlohmann::json json = Asset::toJson(resourceStore);
    std::string    key  = getId().toString() + ".bin";
    json["ResourceKey"] = resourceStore.write(key, payload);
    return json;
}

void RegistryTestAsset::fromJson(const nlohmann::json& json, const CADacomb::ResourceStore& resourceStore)
{
    Asset::fromJson(json, resourceStore);
    std::string key = json.at("ResourceKey").get<std::string>();
    payload         = resourceStore.read(key);
}

const std::vector<uint8_t>& RegistryTestAsset::getPayload() const
{
    return payload;
}

void RegistryTestAsset::setPayload(const std::vector<uint8_t>& payload)
{
    this->payload = payload;
}

TEST_CASE("AssetRegistry/AddLookupRemoveAndClear")
{
    CADacomb::Scene::AssetRegistry registry;
    CHECK(registry.getAssets().empty());

    std::shared_ptr<CADacomb::Scene::RootAsset> root = std::make_shared<CADacomb::Scene::RootAsset>();
    std::shared_ptr<RegistryTestAsset>          part = std::make_shared<RegistryTestAsset>("Part");
    registry.addAsset(root);
    registry.addAsset(part);

    CHECK(registry.getAssets().size() == 2);
    CHECK(registry.hasAsset(root->getId()));
    CHECK(registry.hasAsset(part->getId()));
    CHECK(registry.getAsset(part->getId()).lock() == part);
    CHECK_FALSE(registry.hasAsset(CADacomb::GUID::random()));

    CHECK(registry.removeAsset(part->getId()));
    CHECK_FALSE(registry.hasAsset(part->getId()));
    CHECK_FALSE(registry.removeAsset(part->getId()));

    registry.clear();
    CHECK(registry.getAssets().empty());
}

TEST_CASE("AssetRegistry/JsonRoundTrip")
{
    CADacomb::Scene::AssetRegistry registry;
    auto                           root = std::make_shared<CADacomb::Scene::RootAsset>();
    auto                           part = std::make_shared<RegistryTestAsset>("Bracket");
    std::vector<uint8_t>           data = { 0x10, 0x20, 0x30 };
    part->setPayload(data);

    auto       mountPort = std::make_shared<CADacomb::SceneGraph::FixedPort>();
    glm::dmat4 offset    = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 4.0, 0.0));
    mountPort->setTransformation(offset);
    part->addPort(mountPort);

    registry.addAsset(root);
    registry.addAsset(part);

    CADacomb::MemoryResourceStore store;
    nlohmann::json                json = registry.toJson(store);
    CHECK(json.at("Version").get<int>() == 1);
    CHECK(store.exists(part->getId().toString() + ".bin"));

    CADacomb::Scene::AssetFactory::instance().registerAsset("RegistryTest", []() { return std::make_unique<RegistryTestAsset>(); });

    CADacomb::Scene::AssetRegistry loaded;
    loaded.fromJson(json, store);

    REQUIRE(loaded.getAssets().size() == 2);
    CHECK(loaded.hasAsset(root->getId()));
    auto loadedPart = std::dynamic_pointer_cast<RegistryTestAsset>(loaded.getAsset(part->getId()).lock());
    REQUIRE(loadedPart != nullptr);
    CHECK(loadedPart->getName() == "Bracket");
    CHECK(loadedPart->getPayload() == data);
    REQUIRE(loadedPart->getPorts().size() == 3);
    CHECK(loadedPart->getPorts()[2]->portToMatrix({}) == offset);
}
#endif
