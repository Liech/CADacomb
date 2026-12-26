#pragma once

#include <glm/glm.hpp>

namespace CADacomb::Render
{
    // GPU-packed per-segment polyline frame matching SdfGpuCurveSegment in Slang.
    struct SdfGpuCurveSegment
    {
        glm::vec4 pointA_invBaDot = glm::vec4(0.0f);
        glm::vec4 ba_arcStart     = glm::vec4(0.0f);
        glm::vec4 rightA_ds       = glm::vec4(0.0f);
        glm::vec4 dRight          = glm::vec4(0.0f);
        glm::vec4 upA             = glm::vec4(0.0f);
        glm::vec4 dUp             = glm::vec4(0.0f);
    };
}
