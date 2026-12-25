#include "CADacomb/Geometry/CAD/Curve/CurveSplitter.h"

#include <algorithm>
#include "CADacomb/Geometry/CAD/Interface/Topology/Edge.h"
#include "CADacomb/Math/Interpolation/Gradient.h"

namespace CADacomb::CAD
{
    CurveSplitter::CurveSplitter() {}

    CurveSplitter::~CurveSplitter() {}

    std::vector<SplineSampler> CurveSplitter::splitByCount(const SplineSampler& sampler, size_t count)
    {
        std::vector<SplineSampler> result;
        if (count == 0 || sampler.getLength() <= 1e-12)
        {
            return result;
        }

        result.reserve(count);
        for (size_t i = 0; i < count; i++)
        {
            double t0 = static_cast<double>(i) / static_cast<double>(count);
            double t1 = static_cast<double>(i + 1) / static_cast<double>(count);
            result.push_back(sampler.slice(t0, t1));
        }
        return result;
    }

    std::vector<SplineSampler> CurveSplitter::splitByCount(const SplineSampler& sampler, size_t count, const Interpolation::Gradient& gradient)
    {
        std::vector<SplineSampler> result;
        if (count == 0 || sampler.getLength() <= 1e-12)
        {
            return result;
        }

        std::vector<double> segmentWeights;
        segmentWeights.reserve(count);
        double totalWeight = 0.0;
        for (size_t index = 0; index < count; index++)
        {
            double progress = (count > 1) ? static_cast<double>(index) / static_cast<double>(count - 1) : 0.0;
            double weight   = std::max(gradient.evaluate(progress), minimumStepLength);
            segmentWeights.push_back(weight);
            totalWeight += weight;
        }

        result.reserve(count);
        double accumulatedWeight = 0.0;
        for (size_t index = 0; index < count; index++)
        {
            double startParameter = accumulatedWeight / totalWeight;
            accumulatedWeight += segmentWeights[index];
            double endParameter = (index + 1 == count) ? 1.0 : (accumulatedWeight / totalWeight);
            result.push_back(sampler.slice(startParameter, endParameter));
        }
        return result;
    }

    std::vector<SplineSampler> CurveSplitter::splitByDistance(const SplineSampler& sampler, double distance)
    {
        std::vector<SplineSampler> result;
        double                     totalLength = sampler.getLength();
        if (distance <= 1e-9 || totalLength <= 1e-12)
        {
            return result;
        }

        const size_t maxSegments = 10000;
        double       currentArc  = 0.0;
        while (currentArc + 1e-9 < totalLength && result.size() < maxSegments)
        {
            double nextArc = std::min(currentArc + distance, totalLength);
            result.push_back(sampler.slice(currentArc / totalLength, nextArc / totalLength));
            currentArc = nextArc;
        }
        return result;
    }

    std::vector<SplineSampler> CurveSplitter::splitByDistance(const SplineSampler& sampler, double distance, const Interpolation::Gradient& gradient)
    {
        std::vector<SplineSampler> result;
        double                     totalLength = sampler.getLength();
        if (distance <= 1e-9 || totalLength <= 1e-12)
        {
            return result;
        }

        const size_t maxSegments      = 10000;
        double       currentArcLength = 0.0;
        while (currentArcLength + 1e-9 < totalLength && result.size() < maxSegments)
        {
            double progress      = currentArcLength / totalLength;
            double stepLength    = std::max(distance * gradient.evaluate(progress), minimumStepLength);
            double nextArcLength = std::min(currentArcLength + stepLength, totalLength);
            result.push_back(sampler.slice(currentArcLength / totalLength, nextArcLength / totalLength));
            currentArcLength = nextArcLength;
        }
        return result;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Geometry/CAD/Sm/Kernel/KernelSm.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("CurveSplitter/FixedCount")
{
    CADacomb::CAD::KernelSm              kernel;
    std::unique_ptr<CADacomb::CAD::Edge> line = kernel.getCurveBuilder().createLine(glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 10.0));

    CADacomb::CAD::SplineSampler sampler;
    sampler.build(*line, 32);

    std::vector<CADacomb::CAD::SplineSampler> uniform = CADacomb::CAD::CurveSplitter::splitByCount(sampler, 4);
    REQUIRE(uniform.size() == 4);
    CHECK(uniform[0].getLength() == Catch::Approx(2.5).margin(1e-4));
    CHECK(uniform[3].getLength() == Catch::Approx(2.5).margin(1e-4));
    CHECK(uniform[0].getTransform(0.0)[3].z == Catch::Approx(0.0).margin(1e-4));
    CHECK(uniform[3].getTransform(1.0)[3].z == Catch::Approx(10.0).margin(1e-4));
}

TEST_CASE("CurveSplitter/FixedCountWithGradient")
{
    CADacomb::CAD::KernelSm              kernel;
    std::unique_ptr<CADacomb::CAD::Edge> line = kernel.getCurveBuilder().createLine(glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 10.0));

    CADacomb::CAD::SplineSampler sampler;
    sampler.build(*line, 32);

    CADacomb::Interpolation::Gradient gradient;
    gradient.setInterpolation(CADacomb::Interpolation::InterpolationCurve::Linear);
    gradient.addStop(0.0, 3.0);
    gradient.addStop(1.0, 1.0);

    // Weights at t=0, 0.5, 1.0 are 3.0, 2.0, 1.0 (sum = 6.0) -> lengths 5.0, 3.3333, 1.6667
    std::vector<CADacomb::CAD::SplineSampler> weighted = CADacomb::CAD::CurveSplitter::splitByCount(sampler, 3, gradient);
    REQUIRE(weighted.size() == 3);
    CHECK(weighted[0].getLength() == Catch::Approx(5.0).margin(1e-4));
    CHECK(weighted[1].getLength() == Catch::Approx(10.0 / 3.0).margin(1e-4));
    CHECK(weighted[2].getLength() == Catch::Approx(10.0 / 6.0).margin(1e-4));
    CHECK(weighted[2].getTransform(1.0)[3].z == Catch::Approx(10.0).margin(1e-4));
}

TEST_CASE("CurveSplitter/Distance")
{
    CADacomb::CAD::KernelSm              kernel;
    std::unique_ptr<CADacomb::CAD::Edge> line = kernel.getCurveBuilder().createLine(glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 10.0));

    CADacomb::CAD::SplineSampler sampler;
    sampler.build(*line, 32);

    std::vector<CADacomb::CAD::SplineSampler> segments = CADacomb::CAD::CurveSplitter::splitByDistance(sampler, 3.0);
    REQUIRE(segments.size() == 4);
    CHECK(segments[0].getLength() == Catch::Approx(3.0).margin(1e-4));
    CHECK(segments[1].getLength() == Catch::Approx(3.0).margin(1e-4));
    CHECK(segments[2].getLength() == Catch::Approx(3.0).margin(1e-4));
    CHECK(segments[3].getLength() == Catch::Approx(1.0).margin(1e-4));
}

TEST_CASE("CurveSplitter/DistanceWithGradient")
{
    CADacomb::CAD::KernelSm              kernel;
    std::unique_ptr<CADacomb::CAD::Edge> line = kernel.getCurveBuilder().createLine(glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 10.0));

    CADacomb::CAD::SplineSampler sampler;
    sampler.build(*line, 32);

    CADacomb::Interpolation::Gradient gradient;
    gradient.setInterpolation(CADacomb::Interpolation::InterpolationCurve::Linear);
    gradient.addStop(0.0, 2.0);
    gradient.addStop(1.0, 0.5);

    std::vector<CADacomb::CAD::SplineSampler> segments = CADacomb::CAD::CurveSplitter::splitByDistance(sampler, 2.0, gradient);
    REQUIRE(segments.size() >= 3);
    CHECK(segments[0].getLength() == Catch::Approx(4.0).margin(1e-4));
    CHECK(segments[1].getLength() < segments[0].getLength());
    CHECK(segments.back().getTransform(1.0)[3].z == Catch::Approx(10.0).margin(1e-4));
}
#endif
