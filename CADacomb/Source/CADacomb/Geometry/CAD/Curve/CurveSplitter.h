#pragma once

#include "CADacomb/Geometry/CAD/Curve/SplineSampler.h"

#include <cstddef>
#include <vector>

namespace CADacomb::CAD
{
    // Splits a SplineSampler into contiguous sub-curves by fixed count or arc-length distance.
    class CurveSplitter
    {
      public:
        CurveSplitter();
        virtual ~CurveSplitter();

        static std::vector<SplineSampler> splitByCount(const SplineSampler& sampler, size_t count);
        static std::vector<SplineSampler> splitByDistance(const SplineSampler& sampler, double distance);
    };
}
