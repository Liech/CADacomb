#pragma once

#include <cstdint>

namespace CADacomb
{
    struct HalfEdge
    {
        int64_t target_vertex = -1; // Vertex at the end of this half-edge
        int64_t next          = -1; // Next half-edge in CCW order around the face
        int64_t twin          = -1; // Opposite half-edge
        int64_t face          = -1; // Face this half-edge belongs to
    };
}
