#pragma once

#include <cstdint>
#include <glm/glm.hpp>

namespace CADacomb
{
    struct Vertex
    {
        glm::dvec3 position;
        int64_t    half_edge = -1; // One of the outgoing half-edges
    };
}
