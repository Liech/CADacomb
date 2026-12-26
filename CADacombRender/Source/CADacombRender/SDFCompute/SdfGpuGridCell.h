#pragma once

#include <cstdint>

namespace CADacomb::Render
{
    // GPU-packed 3D culling grid cell matching SdfGpuGridCell in Slang.
    struct SdfGpuGridCell
    {
        uint32_t listOffset = 0u;
        uint32_t curveCount = 0u;
        float    emptyDist  = 0.0f;
        uint32_t pad        = 0u;
    };
}
