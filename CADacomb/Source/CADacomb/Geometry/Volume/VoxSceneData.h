#pragma once

#include "CADacomb/Core/Util/AABB3.h"
#include "CADacomb/Geometry/Volume/SVO/SVO.h"
#include "CADacomb/Math/Interpolation/ColorTable.h"

#include <cstdint>
#include <memory>

namespace CADacomb
{
    // Decoded MagicaVoxel scene data containing an indexed SVO, world bounds, and its ColorTable.
    class VoxSceneData final
    {
      public:
        VoxSceneData();
        VoxSceneData(VoxSceneData&& other) noexcept;
        VoxSceneData& operator=(VoxSceneData&& other) noexcept;
        virtual ~VoxSceneData();

        bool hasSVO() const;

        std::unique_ptr<SVO<uint8_t>> svo;
        AABB3                         aabb;
        Interpolation::ColorTable     colorTable;
    };
}
