#include "CADacomb/Geometry/Volume/MagicaVox/VoxSceneData.h"

#include <utility>

namespace CADacomb
{
    VoxSceneData::VoxSceneData() {}

    VoxSceneData::VoxSceneData(VoxSceneData&& other) noexcept
      : svo(std::move(other.svo))
      , aabb(other.aabb)
      , colorTable(std::move(other.colorTable))
    {
    }

    VoxSceneData& VoxSceneData::operator=(VoxSceneData&& other) noexcept
    {
        if (this != &other)
        {
            svo        = std::move(other.svo);
            aabb       = other.aabb;
            colorTable = std::move(other.colorTable);
        }
        return *this;
    }

    VoxSceneData::~VoxSceneData() {}

    bool VoxSceneData::hasSVO() const
    {
        return svo != nullptr;
    }
}
