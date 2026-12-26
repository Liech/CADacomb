#pragma once

#include <glm/glm.hpp>

namespace CADacomb::Render
{
    // GPU-packed per-child transform and CSG parameters matching SdfGpuChildData in Slang.
    struct SdfGpuChildData
    {
        glm::mat4 invTransform = glm::mat4(1.0f);
        glm::vec4 params       = glm::vec4(1.0f, 0.0f, 0.0f, 0.0f); // x=enabled, y=smoothness, z=op (0=Add,1=Sub,2=Int), w=0
    };
}
