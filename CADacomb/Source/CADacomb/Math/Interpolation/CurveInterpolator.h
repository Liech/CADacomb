#pragma once

#include "CADacomb/Math/Interpolation/InterpolationCurve.h"

#include <vector>

namespace CADacomb::Interpolation
{
    // Evaluates a scalar channel defined by sorted stop positions and values. Positions must be non-empty and ascending; t is clamped to the stop range.
    class CurveInterpolator final
    {
      public:
        CurveInterpolator();
        virtual ~CurveInterpolator();

        static double evaluate(const std::vector<double>& positions, const std::vector<double>& values, double t, InterpolationCurve curve);
        static double ease(InterpolationCurve curve, double s);
        static double tangent(const std::vector<double>& positions, const std::vector<double>& values, size_t index, InterpolationCurve curve);

      private:
        static double slope(const std::vector<double>& positions, const std::vector<double>& values, size_t index);
    };
}