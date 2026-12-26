#pragma once

#include <glm/glm.hpp>

namespace CADacomb::Render
{
    // GPU-packed 3D culling grid header matching SdfGpuGridHeader in Slang.
    struct SdfGpuGridHeader
    {
        glm::vec4  gridMin     = glm::vec4(0.0f); // xyz=gridMin, w=cellHalfDiag
        glm::vec4  invCellSize = glm::vec4(1.0f); // xyz=invCellSize, w=0
        glm::uvec4 gridDim     = glm::uvec4(0u);  // xyz=dim (x==0 => empty curve set), w=cellOffset
    };
}
