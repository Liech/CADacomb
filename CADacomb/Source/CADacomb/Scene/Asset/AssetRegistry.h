#pragma once

#include "CADacomb/Core/Util/GUID.h"

#include <memory>
#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb
{
    class ResourceStore;
}

namespace CADacomb::Scene
{
    class Asset;

    // Stores Assets and resolves GUID to Asset lookups with JSON serialization.
    class AssetRegistry final
    {
      public:
        AssetRegistry();
        virtual ~AssetRegistry();

        void                                       addAsset(std::shared_ptr<Asset> asset);
        bool                                       removeAsset(const GUID& assetId);
        void                                       clear();
        bool                                       hasAsset(const GUID& assetId) const;
        std::weak_ptr<Asset>                       getAsset(const GUID& assetId);
        std::weak_ptr<const Asset>                 getAsset(const GUID& assetId) const;
        const std::vector<std::shared_ptr<Asset>>& getAssets() const;

        nlohmann::json toJson(ResourceStore& resourceStore) const;
        void           fromJson(const nlohmann::json& json, const ResourceStore& resourceStore);

      private:
        std::vector<std::shared_ptr<Asset>> assets;
    };
}
