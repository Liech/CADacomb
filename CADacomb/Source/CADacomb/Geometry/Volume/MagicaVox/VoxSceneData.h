#pragma once

#include "CADacomb/Math/Interpolation/ColorTable.h"
#include "CADacomb/Core/Util/AABB3.h"
#include "CADacomb/Geometry/Volume/SVO/SVO.h"

#include <cstdint>
#include <memory>

namespace CADacomb
{
    // Decoded MagicaVoxel scene data containing an indexed SVO, world bounds, and its ColorTable.
    class VoxSceneData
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
