#pragma once

#include <glm/glm.hpp>

namespace CADacomb::Render
{
    // GPU-packed per-curve header matching SdfGpuCurveHeader in Slang.
    struct SdfGpuCurveHeader
    {
        glm::uvec4 meta    = glm::uvec4(0u);  // x=segOffset, y=segCount, z=curveIndex, w=curveCount
        glm::vec4  lengths = glm::vec4(0.0f); // x=length, y=invLength, z=globalStart, w=invTotalLength
        glm::vec4  bounds  = glm::vec4(0.0f); // x=padBound, y=smoothBlend, z=0, w=0
    };
}
