#pragma once

#include "CADacomb/Geometry/CAD/Curve/SplineSampler.h"

#include <cstddef>
#include <vector>

namespace CADacomb::Interpolation
{
    class Gradient;
}

namespace CADacomb::CAD
{
    // Splits a SplineSampler into contiguous sub-curves by fixed count or arc-length distance,
    // optionally scaled by a Gradient along the curve parameter.
    class CurveSplitter
    {
      public:
        static constexpr double minimumStepLength = 1e-4;

        CurveSplitter();
        virtual ~CurveSplitter();

        static std::vector<SplineSampler> splitByCount(const SplineSampler& sampler, size_t count);
        static std::vector<SplineSampler> splitByCount(const SplineSampler& sampler, size_t count, const Interpolation::Gradient& gradient);
        static std::vector<SplineSampler> splitByDistance(const SplineSampler& sampler, double distance);
        static std::vector<SplineSampler> splitByDistance(const SplineSampler& sampler, double distance, const Interpolation::Gradient& gradient);
    };
}
