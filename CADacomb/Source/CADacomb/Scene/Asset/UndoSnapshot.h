#pragma once

#include "CADacomb/Core/Binary/Storage/MemoryResourceStore.h"

#include <cstddef>
#include <memory>
#include <nlohmann/json.hpp>

namespace CADacomb::Scene
{
    // Immutable undo payload storing a SceneGraph state together with 0 to n serialized Assets.
    class UndoSnapshot
    {
      public:
        UndoSnapshot();
        UndoSnapshot(nlohmann::json sceneGraphJson, nlohmann::json assetsJson, std::shared_ptr<const MemoryResourceStore> resourceStore);
        virtual ~UndoSnapshot();

        bool   isEmpty() const;
        size_t getAssetCount() const;
        size_t getSizeInBytes() const;

        const nlohmann::json&      getSceneGraphJson() const;
        const nlohmann::json&      getAssetsJson() const;
        const MemoryResourceStore& getResourceStore() const;

      private:
        nlohmann::json                             sceneGraphJson;
        nlohmann::json                             assetsJson;
        std::shared_ptr<const MemoryResourceStore> resourceStore;
        size_t                                     jsonByteSize = 0;
        bool                                       empty        = true;
    };
}
