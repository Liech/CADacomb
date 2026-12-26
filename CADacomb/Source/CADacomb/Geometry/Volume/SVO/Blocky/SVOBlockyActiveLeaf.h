#pragma once

#include <cstdint>
#include <glm/glm.hpp>

namespace CADacomb
{
    struct SVOBlockyActiveLeaf
    {
        glm::ivec3 offset;
        uint32_t   size;
        bool       solid;
    };
}
