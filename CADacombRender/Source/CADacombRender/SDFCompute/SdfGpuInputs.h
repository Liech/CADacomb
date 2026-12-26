#pragma once

#include "CADacomb/Geometry/SDF/SdfCurveGrid.h"
#include "CADacombRender/SDFCompute/SdfGpuChildData.h"
#include "CADacombRender/SDFCompute/SdfGpuCurveHeader.h"
#include "CADacombRender/SDFCompute/SdfGpuCurveSegment.h"
#include "CADacombRender/SDFCompute/SdfGpuGridCell.h"
#include "CADacombRender/SDFCompute/SdfGpuGridHeader.h"

#include <cstdint>
#include <glm/glm.hpp>
#include <vector>

namespace CADacomb::Render
{
    // Collected GPU input buffers for a CADacomb::Sdf tree (numbers, gradients, child transforms/CSG params, and curve grids).
    struct SdfGpuInputs
    {
        std::vector<float>                  numbers;
        std::vector<glm::uvec4>             gradientHeaders;
        std::vector<glm::vec4>              gradientStops;
        std::vector<SdfGpuChildData>        childTransforms;
        std::vector<SdfGpuCurveHeader>      curveHeaders;
        std::vector<SdfGpuCurveSegment>     curveSegments;
        std::vector<SdfGpuGridHeader>       gridHeaders;
        std::vector<SdfGpuGridCell>         gridCells;
        std::vector<uint32_t>               gridIndices;
        std::vector<CADacomb::SdfCurveGrid> cpuGrids;
        std::vector<uint32_t>               curveSetCurveOffsets;
    };
}
