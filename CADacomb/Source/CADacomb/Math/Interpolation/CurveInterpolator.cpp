#include "CADacomb/Math/Interpolation/CurveInterpolator.h"

#include <algorithm>
#include <glm/glm.hpp>

namespace CADacomb::Interpolation
{
    CurveInterpolator::CurveInterpolator() {}

    CurveInterpolator::~CurveInterpolator() {}

    double CurveInterpolator::evaluate(const std::vector<double>& positions, const std::vector<double>& values, double t, InterpolationCurve curve)
    {
        size_t count = positions.size();
        if (count == 1 || t <= positions.front())
        {
            return values.front();
        }
        if (t >= positions.back())
        {
            return values.back();
        }

        size_t next   = std::upper_bound(positions.begin(), positions.end(), t) - positions.begin();
        size_t index  = next - 1;
        double span   = positions[next] - positions[index];
        double s      = (t - positions[index]) / span;
        double valueA = values[index];
        double valueB = values[next];

        if (curve == InterpolationCurve::Step)
        {
            return valueA;
        }

        if (curve == InterpolationCurve::MonotoneCubic || curve == InterpolationCurve::CatmullRom)
        {
            double s2 = s * s;
            double s3 = s2 * s;
            double m0 = tangent(positions, values, index, curve);
            double m1 = tangent(positions, values, next, curve);
            return (2.0 * s3 - 3.0 * s2 + 1.0) * valueA + (s3 - 2.0 * s2 + s) * span * m0 + (-2.0 * s3 + 3.0 * s2) * valueB + (s3 - s2) * span * m1;
        }

        return glm::mix(valueA, valueB, ease(curve, s));
    }

    double CurveInterpolator::ease(InterpolationCurve curve, double s)
    {
        switch (curve)
        {
            case InterpolationCurve::Smoothstep:
                return s * s * (3.0 - 2.0 * s);
            case InterpolationCurve::Smootherstep:
                return s * s * s * (s * (s * 6.0 - 15.0) + 10.0);
            case InterpolationCurve::EaseIn:
                return s * s * s;
            case InterpolationCurve::EaseOut:
                return 1.0 - (1.0 - s) * (1.0 - s) * (1.0 - s);
            case InterpolationCurve::EaseInOut:
            {
                double r = -2.0 * s + 2.0;
                return s < 0.5 ? 4.0 * s * s * s : 1.0 - r * r * r * 0.5;
            }
            default:
                return s;
        }
    }

    double CurveInterpolator::slope(const std::vector<double>& positions, const std::vector<double>& values, size_t index)
    {
        return (values[index + 1] - values[index]) / (positions[index + 1] - positions[index]);
    }

    double CurveInterpolator::tangent(const std::vector<double>& positions, const std::vector<double>& values, size_t index, InterpolationCurve curve)
    {
        size_t last = positions.size() - 1;
        if (index == 0)
        {
            return slope(positions, values, 0);
        }
        if (index == last)
        {
            return slope(positions, values, last - 1);
        }

        if (curve == InterpolationCurve::CatmullRom)
        {
            return (values[index + 1] - values[index - 1]) / (positions[index + 1] - positions[index - 1]);
        }

        double slopeBefore = slope(positions, values, index - 1);
        double slopeAfter  = slope(positions, values, index);
        if (slopeBefore * slopeAfter <= 0.0)
        {
            return 0.0;
        }

        double spanBefore = positions[index] - positions[index - 1];
        double spanAfter  = positions[index + 1] - positions[index];
        double weightA    = 2.0 * spanAfter + spanBefore;
        double weightB    = spanAfter + 2.0 * spanBefore;
        return (weightA + weightB) / (weightA / slopeBefore + weightB / slopeAfter);
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("CurveInterpolator/ClampsAndLinear")
{
    std::vector<double> positions = { 0.0, 1.0 };
    std::vector<double> values    = { 2.0, 4.0 };

    CHECK(CADacomb::Interpolation::CurveInterpolator::evaluate(positions, values, -1.0, CADacomb::Interpolation::InterpolationCurve::Linear) == Catch::Approx(2.0));
    CHECK(CADacomb::Interpolation::CurveInterpolator::evaluate(positions, values, 0.5, CADacomb::Interpolation::InterpolationCurve::Linear) == Catch::Approx(3.0));
    CHECK(CADacomb::Interpolation::CurveInterpolator::evaluate(positions, values, 2.0, CADacomb::Interpolation::InterpolationCurve::Linear) == Catch::Approx(4.0));
}

TEST_CASE("CurveInterpolator/StepHoldsPreviousValue")
{
    std::vector<double> positions = { 0.0, 0.5, 1.0 };
    std::vector<double> values    = { 1.0, 2.0, 3.0 };

    CHECK(CADacomb::Interpolation::CurveInterpolator::evaluate(positions, values, 0.49, CADacomb::Interpolation::InterpolationCurve::Step) == Catch::Approx(1.0));
    CHECK(CADacomb::Interpolation::CurveInterpolator::evaluate(positions, values, 0.5, CADacomb::Interpolation::InterpolationCurve::Step) == Catch::Approx(2.0));
}

TEST_CASE("CurveInterpolator/EasingsHitMidpointAndEndpoints")
{
    CHECK(CADacomb::Interpolation::CurveInterpolator::ease(CADacomb::Interpolation::InterpolationCurve::Smoothstep, 0.5) == Catch::Approx(0.5));
    CHECK(CADacomb::Interpolation::CurveInterpolator::ease(CADacomb::Interpolation::InterpolationCurve::Smootherstep, 0.5) == Catch::Approx(0.5));
    CHECK(CADacomb::Interpolation::CurveInterpolator::ease(CADacomb::Interpolation::InterpolationCurve::EaseInOut, 0.5) == Catch::Approx(0.5));
    CHECK(CADacomb::Interpolation::CurveInterpolator::ease(CADacomb::Interpolation::InterpolationCurve::EaseIn, 1.0) == Catch::Approx(1.0));
    CHECK(CADacomb::Interpolation::CurveInterpolator::ease(CADacomb::Interpolation::InterpolationCurve::EaseOut, 0.0) == Catch::Approx(0.0));
    CHECK(CADacomb::Interpolation::CurveInterpolator::ease(CADacomb::Interpolation::InterpolationCurve::EaseIn, 0.5) < 0.5);
    CHECK(CADacomb::Interpolation::CurveInterpolator::ease(CADacomb::Interpolation::InterpolationCurve::EaseOut, 0.5) > 0.5);
}

TEST_CASE("CurveInterpolator/MonotoneCubicDoesNotOvershoot")
{
    std::vector<double> positions = { 0.0, 0.4, 0.5, 1.0 };
    std::vector<double> values    = { 0.0, 0.0, 1.0, 1.0 };

    for (int i = 0; i <= 100; i++)
    {
        double v = CADacomb::Interpolation::CurveInterpolator::evaluate(positions, values, i / 100.0, CADacomb::Interpolation::InterpolationCurve::MonotoneCubic);
        CHECK(v >= -1e-12);
        CHECK(v <= 1.0 + 1e-12);
    }
}

TEST_CASE("CurveInterpolator/CatmullRomPassesThroughStops")
{
    std::vector<double> positions = { 0.0, 0.3, 1.0 };
    std::vector<double> values    = { 1.0, 5.0, 2.0 };

    CHECK(CADacomb::Interpolation::CurveInterpolator::evaluate(positions, values, 0.3, CADacomb::Interpolation::InterpolationCurve::CatmullRom) == Catch::Approx(5.0));
}
#endif