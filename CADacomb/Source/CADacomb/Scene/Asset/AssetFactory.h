#pragma once

#include <functional>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace CADacomb
{
    class ResourceStore;
}

namespace CADacomb::Scene
{
    class Asset;

    // Factory creating concrete Asset instances by registered type string.
    class AssetFactory final
    {
      public:
        AssetFactory();
        virtual ~AssetFactory();

        static AssetFactory& instance();

        void                     registerAsset(const std::string& assetType, const std::function<std::unique_ptr<Asset>()>& creator);
        bool                     isRegistered(const std::string& assetType) const;
        std::vector<std::string> getRegisteredTypes() const;
        std::unique_ptr<Asset>   create(const std::string& assetType) const;
        std::unique_ptr<Asset>   fromJson(const nlohmann::json& json, const ResourceStore& resourceStore) const;

      private:
        std::unordered_map<std::string, std::function<std::unique_ptr<Asset>()>> creators;
    };
}
