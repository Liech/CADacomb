#include "CADacomb/Geometry/CAD/Curve/CurveSplitter.h"

#include <algorithm>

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
#endif
