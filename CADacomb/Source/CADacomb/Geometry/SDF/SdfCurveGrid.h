#pragma once

#include "CADacomb/Geometry/SDF/SdfCurveGridCell.h"

#include <cstdint>
#include <glm/glm.hpp>
#include <vector>

namespace CADacomb
{
    // 3D uniform spatial culling grid with distance-sorted curve lists and empty-space distances.
    struct SdfCurveGrid
    {
        glm::vec3                     gridMin     = glm::vec3(0.0f);
        glm::vec3                     cellSize    = glm::vec3(1.0f);
        glm::vec3                     invCellSize = glm::vec3(1.0f);
        glm::uvec3                    dim         = glm::uvec3(1u, 1u, 1u);
        std::vector<SdfCurveGridCell> cells;
        std::vector<uint32_t>         curveIndices;
    };
}
