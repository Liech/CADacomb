#include "AssetFactory.h"

#include "CADacomb/Core/Binary/Storage/ResourceStore.h"
#include "CADacomb/Scene/Asset/Asset.h"

#include <algorithm>
#include <stdexcept>

namespace CADacomb::Scene
{
    AssetFactory::AssetFactory() {}

    AssetFactory::~AssetFactory() {}

    void AssetFactory::registerAsset(const std::string& assetType, const std::function<std::unique_ptr<Asset>()>& creator)
    {
        creators[assetType] = creator;
    }

    bool AssetFactory::isRegistered(const std::string& assetType) const
    {
        return creators.find(assetType) != creators.end();
    }

    std::vector<std::string> AssetFactory::getRegisteredTypes() const
    {
        std::vector<std::string> types;
        types.reserve(creators.size());
        for (const auto& entry : creators)
        {
            types.push_back(entry.first);
        }
        std::sort(types.begin(), types.end());
        return types;
    }

    std::unique_ptr<Asset> AssetFactory::create(const std::string& assetType) const
    {
        std::unordered_map<std::string, std::function<std::unique_ptr<Asset>()>>::const_iterator it = creators.find(assetType);
        if (it == creators.end())
        {
            throw std::runtime_error("Unknown Asset type: " + assetType);
        }

        return it->second();
    }

    std::unique_ptr<Asset> AssetFactory::fromJson(const nlohmann::json& json, const ResourceStore& resourceStore) const
    {
        std::string            assetType = json.at("Type").get<std::string>();
        std::unique_ptr<Asset> asset     = create(assetType);
        asset->fromJson(json, resourceStore);
        return asset;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Core/Binary/Storage/MemoryResourceStore.h"

#include <catch2/catch_test_macros.hpp>

class SampleFactoryAsset : public CADacomb::Scene::Asset
{
  public:
    SampleFactoryAsset();
    virtual ~SampleFactoryAsset();

    std::string getType() const override;
};

SampleFactoryAsset::SampleFactoryAsset() {}

SampleFactoryAsset::~SampleFactoryAsset() {}

std::string SampleFactoryAsset::getType() const
{
    return "SampleAsset";
}

TEST_CASE("AssetFactory/RegisterCreateAndJsonRoundTrip")
{
    CADacomb::Scene::AssetFactory factory;
    CHECK_FALSE(factory.isRegistered("SampleAsset"));
    CHECK_THROWS_AS(factory.create("SampleAsset"), std::runtime_error);

    factory.registerAsset("SampleAsset", []() { return std::make_unique<SampleFactoryAsset>(); });

    CHECK(factory.isRegistered("SampleAsset"));

    SampleFactoryAsset original;
    CADacomb::GUID     customId = CADacomb::GUID::random();
    original.setId(customId);
    original.setName("PartA");

    CADacomb::MemoryResourceStore           store;
    std::unique_ptr<CADacomb::Scene::Asset> loaded = factory.fromJson(original.toJson(store), store);
    REQUIRE(loaded != nullptr);
    CHECK(loaded->getType() == "SampleAsset");
    CHECK(loaded->getId() == customId);
    CHECK(loaded->getName() == "PartA");
}
#endif
