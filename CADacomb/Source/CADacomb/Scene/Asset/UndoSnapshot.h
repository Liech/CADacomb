#pragma once

#include "CADacomb/Core/Util/GUID.h"

#include <cstddef>
#include <memory>
#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb
{
    class MemoryResourceStore;
}

namespace CADacomb::SceneGraph
{
    class SceneGraph;
}

namespace CADacomb::Scene
{
    class AssetRegistry;

    // Immutable undo payload storing a SceneGraph state together with 0 to n serialized Assets.
    class UndoSnapshot final
    {
      public:
        UndoSnapshot();
        UndoSnapshot(nlohmann::json sceneGraphJson, nlohmann::json assetsJson, std::shared_ptr<const MemoryResourceStore> resourceStore);
        virtual ~UndoSnapshot();

        static UndoSnapshot capture(const AssetRegistry& registry, const SceneGraph::SceneGraph& graph, const std::vector<GUID>& assetIds = {});
        static UndoSnapshot captureFull(const AssetRegistry& registry, const SceneGraph::SceneGraph& graph);
        void                restore(AssetRegistry& registry, const std::shared_ptr<SceneGraph::SceneGraph>& graph) const;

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
