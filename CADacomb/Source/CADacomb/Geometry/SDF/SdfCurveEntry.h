#pragma once

#include "CADacomb/Geometry/SDF/SdfCurveFrame.h"

#include <vector>

namespace CADacomb
{
    // Single sampled curve polyline with arc-length metadata.
    struct SdfCurveEntry
    {
        std::vector<SdfCurveFrame> frames;
        double                     length      = 0.0;
        double                     globalStart = 0.0;
    };
}
