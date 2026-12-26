#pragma once

#include <cstdint>

namespace CADacomb
{
    // Single cell in a 3D spatial culling grid over a curve set.
    struct SdfCurveGridCell
    {
        uint32_t listOffset = 0u;
        uint32_t curveCount = 0u;
        float    emptyDist  = 0.0f;
        uint32_t pad        = 0u;
    };
}
