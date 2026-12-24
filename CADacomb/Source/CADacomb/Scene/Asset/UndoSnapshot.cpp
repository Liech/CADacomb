#include "UndoSnapshot.h"

#include "CADacomb/Core/Binary/Storage/MemoryResourceStore.h"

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
#include <catch2/catch_test_macros.hpp>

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
      { { "Version", 1 }, { "Type", "TrackedAsset" } }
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
#endif
