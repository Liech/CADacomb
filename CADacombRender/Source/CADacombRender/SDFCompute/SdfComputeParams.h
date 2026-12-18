#pragma once

#include <glm/glm.hpp>

namespace CADacomb::Render
{
    // Uniform buffer payload matching Slang SdfComputeParams layout for SDF compute shaders.
    struct SdfComputeParams
    {
      public:
        SdfComputeParams();

        glm::vec4  aabbMin{ 0.0f, 0.0f, 0.0f, 0.0f };
        glm::vec4  voxelSize{ 1.0f, 1.0f, 1.0f, 0.0f };
        glm::uvec4 counts{ 0u, 0u, 0u, 0u };
    };
}
