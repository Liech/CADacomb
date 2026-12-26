#pragma once

#include <cstdint>

namespace CADacomb
{
    struct Face
    {
        int64_t half_edge = -1; // One of the half-edges forming the boundary
    };
}
