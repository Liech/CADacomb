#include "SplineSampler.h"
#include <cassert>
#include "CADacomb/Geometry/CAD/Interface/Topology/Edge.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Wire.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>

namespace CADacomb::CAD
{
    SplineSampler::SplineSampler()
      : totalLength(0.0)
    {
    }

    SplineSampler::~SplineSampler() {}

    void SplineSampler::build(const Edge& edge, size_t sampleCount)
    {
        clear();
        sampleEdge(edge, sampleCount);
    }

    void SplineSampler::build(const Wire& wire, size_t samplesPerEdge)
    {
        clear();
        std::vector<std::unique_ptr<Edge>> edges = wire.getEdges();
        for (const std::unique_ptr<Edge>& edge : edges)
        {
            sampleEdge(*edge, samplesPerEdge);
        }
    }

    double SplineSampler::getLength() const
    {
        return totalLength;
    }

    const std::vector<glm::dvec3>& SplineSampler::getPositions() const
    {
        return positions;
    }

    glm::dmat4 SplineSampler::getTransform(double progress, double twistRadians) const
    {
        if (positions.empty())
        {
            return glm::dmat4(1.0);
        }
        if (positions.size() == 1 || totalLength <= 1e-12)
        {
            return buildMatrix(positions.front(), tangents.front(), normals.front(), twistRadians);
        }

        double clampedProgress  = std::clamp(progress, 0.0, 1.0);
        double clampedArcLength = clampedProgress * totalLength;
        if (clampedArcLength <= 0.0)
        {
            return buildMatrix(positions.front(), tangents.front(), normals.front(), twistRadians);
        }
        if (clampedArcLength >= totalLength)
        {
            return buildMatrix(positions.back(), tangents.back(), normals.back(), twistRadians);
        }

        size_t segmentIndex  = findSegmentIndex(clampedArcLength);
        size_t nextIndex     = segmentIndex + 1;
        double segmentLength = arcLengths[nextIndex] - arcLengths[segmentIndex];
        double alpha         = (segmentLength > 1e-12) ? (clampedArcLength - arcLengths[segmentIndex]) / segmentLength : 0.0;

        glm::dvec3 position = glm::mix(positions[segmentIndex], positions[nextIndex], alpha);
        glm::dvec3 tangent  = normalizeOrFallback(glm::mix(tangents[segmentIndex], tangents[nextIndex], alpha), tangents[segmentIndex]);

        glm::dvec3 normal;
        if (glm::dot(normals[segmentIndex], normals[nextIndex]) > -0.5)
        {
            glm::dvec3 blendedNormal = glm::mix(normals[segmentIndex], normals[nextIndex], alpha);
            blendedNormal            = blendedNormal - glm::dot(blendedNormal, tangent) * tangent;
            normal                   = normalizeOrFallback(blendedNormal, transportNormalDoubleReflection(segmentIndex, position, tangent));
        }
        else
        {
            normal = transportNormalDoubleReflection(segmentIndex, position, tangent);
        }

        return buildMatrix(position, tangent, normal, twistRadians);
    }

    double SplineSampler::findClosestProgress(const glm::dvec3& point) const
    {
        if (positions.size() < 2 || totalLength <= 1e-12)
        {
            return 0.0;
        }

        double bestDistanceSq = std::numeric_limits<double>::max();
        double bestArcLength  = 0.0;

        for (size_t i = 0; i + 1 < positions.size(); i++)
        {
            const glm::dvec3& pA        = positions[i];
            const glm::dvec3& pB        = positions[i + 1];
            glm::dvec3        segment   = pB - pA;
            double            segmentL2 = glm::dot(segment, segment);
            double            alpha     = 0.0;
            if (segmentL2 > 1e-24)
            {
                alpha = std::clamp(glm::dot(point - pA, segment) / segmentL2, 0.0, 1.0);
            }

            glm::dvec3 projected  = pA + alpha * segment;
            glm::dvec3 diff       = point - projected;
            double     distanceSq = glm::dot(diff, diff);
            if (distanceSq < bestDistanceSq)
            {
                bestDistanceSq = distanceSq;
                bestArcLength  = glm::mix(arcLengths[i], arcLengths[i + 1], alpha);
            }
        }

        return std::clamp(bestArcLength / totalLength, 0.0, 1.0);
    }

    SplineSampler SplineSampler::slice(double startProgress, double endProgress) const
    {
        SplineSampler result;
        if (positions.size() < 2 || totalLength <= 1e-12)
        {
            return result;
        }

        double clampedStart = std::clamp(startProgress, 0.0, 1.0);
        double clampedEnd   = std::clamp(endProgress, 0.0, 1.0);
        if (clampedEnd <= clampedStart + 1e-12)
        {
            return result;
        }

        double startArc = clampedStart * totalLength;
        double endArc   = clampedEnd * totalLength;

        glm::dmat4 startTf = getTransform(clampedStart, 0.0);
        result.positions.push_back(glm::dvec3(startTf[3]));
        result.normals.push_back(glm::normalize(glm::dvec3(startTf[0])));
        result.tangents.push_back(glm::normalize(glm::dvec3(startTf[2])));
        result.arcLengths.push_back(0.0);

        for (size_t i = 0; i < positions.size(); i++)
        {
            if (arcLengths[i] > startArc + 1e-9 && arcLengths[i] < endArc - 1e-9)
            {
                double step = glm::length(positions[i] - result.positions.back());
                if (step > 1e-12)
                {
                    result.totalLength += step;
                    result.positions.push_back(positions[i]);
                    result.tangents.push_back(tangents[i]);
                    result.normals.push_back(normals[i]);
                    result.arcLengths.push_back(result.totalLength);
                }
            }
        }

        glm::dmat4 endTf  = getTransform(clampedEnd, 0.0);
        glm::dvec3 endPos = glm::dvec3(endTf[3]);
        double     step   = glm::length(endPos - result.positions.back());
        if (step > 1e-12)
        {
            result.totalLength += step;
            result.positions.push_back(endPos);
            result.normals.push_back(glm::normalize(glm::dvec3(endTf[0])));
            result.tangents.push_back(glm::normalize(glm::dvec3(endTf[2])));
            result.arcLengths.push_back(result.totalLength);
        }

        return result;
    }

    nlohmann::json SplineSampler::toJson() const
    {
        nlohmann::json posJson  = nlohmann::json::array();
        nlohmann::json tanJson  = nlohmann::json::array();
        nlohmann::json normJson = nlohmann::json::array();
        for (size_t i = 0; i < positions.size(); i++)
        {
            posJson.push_back({ positions[i].x, positions[i].y, positions[i].z });
            tanJson.push_back({ tangents[i].x, tangents[i].y, tangents[i].z });
            normJson.push_back({ normals[i].x, normals[i].y, normals[i].z });
        }

        nlohmann::json json;
        json["Version"]     = 1;
        json["TotalLength"] = totalLength;
        json["Positions"]   = posJson;
        json["Tangents"]    = tanJson;
        json["Normals"]     = normJson;
        json["ArcLengths"]  = arcLengths;
        return json;
    }

    void SplineSampler::fromJson(const nlohmann::json& json)
    {
        assert(json.at("Version").get<int>() == 1);

        clear();
        totalLength = json.at("TotalLength").get<double>();

        for (const nlohmann::json& p : json.at("Positions"))
        {
            positions.emplace_back(p.at(0).get<double>(), p.at(1).get<double>(), p.at(2).get<double>());
        }
        for (const nlohmann::json& t : json.at("Tangents"))
        {
            tangents.emplace_back(t.at(0).get<double>(), t.at(1).get<double>(), t.at(2).get<double>());
        }
        for (const nlohmann::json& n : json.at("Normals"))
        {
            normals.emplace_back(n.at(0).get<double>(), n.at(1).get<double>(), n.at(2).get<double>());
        }
        arcLengths = json.at("ArcLengths").get<std::vector<double>>();
    }

    void SplineSampler::clear()
    {
        positions.clear();
        tangents.clear();
        normals.clear();
        arcLengths.clear();
        totalLength = 0.0;
    }

    void SplineSampler::sampleEdge(const Edge& edge, size_t sampleCount)
    {
        size_t                    steps = std::max<size_t>(sampleCount, 2);
        std::pair<double, double> range = edge.getParameterRange();
        double                    t0    = (edge.getOrientation() == Orientation::Reversed) ? range.second : range.first;
        double                    t1    = (edge.getOrientation() == Orientation::Reversed) ? range.first : range.second;
        double                    tSpan = t1 - t0;

        for (size_t i = 0; i <= steps; i++)
        {
            double     u        = static_cast<double>(i) / static_cast<double>(steps);
            double     param    = t0 + tSpan * u;
            glm::dvec3 position = edge.evaluatePoint(param);
            glm::dvec3 tangent  = edge.evaluateTangent(param);
            appendSample(position, tangent);
        }
    }

    void SplineSampler::appendSample(const glm::dvec3& position, const glm::dvec3& tangent)
    {
        if (positions.empty())
        {
            glm::dvec3 unitTangent = normalizeOrFallback(tangent, glm::dvec3(0.0, 0.0, 1.0));
            glm::dvec3 normal      = computeInitialNormal(unitTangent);
            positions.push_back(position);
            tangents.push_back(unitTangent);
            normals.push_back(normal);
            arcLengths.push_back(0.0);
            totalLength = 0.0;
            return;
        }

        size_t previousIndex = positions.size() - 1;
        double stepLength    = glm::length(position - positions[previousIndex]);
        if (stepLength <= 1e-12)
        {
            return;
        }

        glm::dvec3 unitTangent = normalizeOrFallback(tangent, normalizeOrFallback(position - positions[previousIndex], tangents[previousIndex]));
        glm::dvec3 normal      = transportNormalDoubleReflection(previousIndex, position, unitTangent);

        totalLength += stepLength;
        positions.push_back(position);
        tangents.push_back(unitTangent);
        normals.push_back(normal);
        arcLengths.push_back(totalLength);
    }

    glm::dvec3 SplineSampler::computeInitialNormal(const glm::dvec3& tangent) const
    {
        glm::dvec3 fallbackAxis = (std::abs(tangent.y) < 0.9) ? glm::dvec3(0.0, 1.0, 0.0) : glm::dvec3(1.0, 0.0, 0.0);
        glm::dvec3 projected    = fallbackAxis - glm::dot(fallbackAxis, tangent) * tangent;
        return glm::normalize(projected);
    }

    glm::dvec3 SplineSampler::transportNormalDoubleReflection(size_t previousIndex, const glm::dvec3& nextPosition, const glm::dvec3& nextTangent) const
    {
        glm::dvec3 v1 = nextPosition - positions[previousIndex];
        double     c1 = glm::dot(v1, v1);

        glm::dvec3 reflectedNormal  = normals[previousIndex];
        glm::dvec3 reflectedTangent = tangents[previousIndex];
        if (c1 > 1e-24)
        {
            reflectedNormal  = reflectedNormal - (2.0 / c1) * glm::dot(v1, reflectedNormal) * v1;
            reflectedTangent = reflectedTangent - (2.0 / c1) * glm::dot(v1, reflectedTangent) * v1;
        }

        glm::dvec3 v2 = nextTangent - reflectedTangent;
        double     c2 = glm::dot(v2, v2);

        glm::dvec3 nextNormal = reflectedNormal;
        if (c2 > 1e-24)
        {
            nextNormal = nextNormal - (2.0 / c2) * glm::dot(v2, nextNormal) * v2;
        }

        nextNormal = nextNormal - glm::dot(nextNormal, nextTangent) * nextTangent;
        return normalizeOrFallback(nextNormal, computeInitialNormal(nextTangent));
    }

    glm::dvec3 SplineSampler::normalizeOrFallback(const glm::dvec3& vector, const glm::dvec3& fallback) const
    {
        double len = glm::length(vector);
        if (len > 1e-12)
        {
            return vector / len;
        }
        return fallback;
    }

    size_t SplineSampler::findSegmentIndex(double clampedArcLength) const
    {
        size_t low  = 0;
        size_t high = arcLengths.size() - 2;
        while (low < high)
        {
            size_t mid = low + (high - low + 1) / 2;
            if (arcLengths[mid] <= clampedArcLength)
            {
                low = mid;
            }
            else
            {
                high = mid - 1;
            }
        }
        return low;
    }

    glm::dmat4 SplineSampler::buildMatrix(const glm::dvec3& position, const glm::dvec3& tangent, const glm::dvec3& normal, double twistRadians) const
    {
        glm::dvec3 binormal      = normalizeOrFallback(glm::cross(tangent, normal), glm::dvec3(0.0, 1.0, 0.0));
        glm::dvec3 finalNormal   = normal;
        glm::dvec3 finalBinormal = binormal;

        if (std::abs(twistRadians) > 1e-12)
        {
            double cosAngle = std::cos(twistRadians);
            double sinAngle = std::sin(twistRadians);
            finalNormal     = cosAngle * normal + sinAngle * binormal;
            finalBinormal   = -sinAngle * normal + cosAngle * binormal;
        }

        glm::dmat4 matrix(1.0);
        matrix[0] = glm::dvec4(finalNormal, 0.0);
        matrix[1] = glm::dvec4(finalBinormal, 0.0);
        matrix[2] = glm::dvec4(tangent, 0.0);
        matrix[3] = glm::dvec4(position, 1.0);
        return matrix;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Geometry/CAD/Sm/Kernel/KernelSm.h"
#include <cassert>

#include <cassert>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("SplineSampler/StraightLineLengthAndMidpoint")
{
    CADacomb::CAD::KernelSm              kernel;
    std::unique_ptr<CADacomb::CAD::Edge> line = kernel.getCurveBuilder().createLine(glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 10.0));

    CADacomb::CAD::SplineSampler sampler;
    sampler.build(*line, 16);

    CHECK(sampler.getLength() == Catch::Approx(10.0).margin(1e-6));

    glm::dmat4 mid = sampler.getTransform(0.5);
    CHECK(mid[3].x == Catch::Approx(0.0).margin(1e-6));
    CHECK(mid[3].y == Catch::Approx(0.0).margin(1e-6));
    CHECK(mid[3].z == Catch::Approx(5.0).margin(1e-6));
    CHECK(mid[2].z == Catch::Approx(1.0).margin(1e-6));
    CHECK(glm::determinant(glm::dmat3(mid)) == Catch::Approx(1.0).margin(1e-9));
}

TEST_CASE("SplineSampler/TwistRotatesAroundTangent")
{
    CADacomb::CAD::KernelSm              kernel;
    std::unique_ptr<CADacomb::CAD::Edge> line = kernel.getCurveBuilder().createLine(glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 10.0));

    CADacomb::CAD::SplineSampler sampler;
    sampler.build(*line, 8);

    double     halfPi  = 1.5707963267948966;
    glm::dmat4 base    = sampler.getTransform(0.5, 0.0);
    glm::dmat4 twisted = sampler.getTransform(0.5, halfPi);

    CHECK(glm::dot(glm::dvec3(base[0]), glm::dvec3(twisted[0])) == Catch::Approx(0.0).margin(1e-9));
    CHECK(glm::dot(glm::dvec3(base[1]), glm::dvec3(twisted[0])) == Catch::Approx(1.0).margin(1e-9));
    CHECK(glm::determinant(glm::dmat3(twisted)) == Catch::Approx(1.0).margin(1e-9));
}

TEST_CASE("SplineSampler/SCurveSplineHasNoFlipAcrossInflection")
{
    CADacomb::CAD::KernelSm              kernel;
    std::vector<glm::dvec3>              points = { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(2.0, 0.0, 3.0), glm::dvec3(-2.0, 0.0, 7.0), glm::dvec3(0.0, 0.0, 10.0) };
    std::unique_ptr<CADacomb::CAD::Edge> spline = kernel.getCurveBuilder().createSpline(points, true, false);

    CADacomb::CAD::SplineSampler sampler;
    sampler.build(*spline, 128);

    glm::dmat4 previous = sampler.getTransform(0.0);
    for (int i = 1; i <= 50; i++)
    {
        double     progress = static_cast<double>(i) / 50.0;
        glm::dmat4 current  = sampler.getTransform(progress);
        CHECK(glm::dot(glm::dvec3(previous[0]), glm::dvec3(current[0])) > 0.95);
        CHECK(glm::dot(glm::dvec3(current[2]), glm::dvec3(current[0])) == Catch::Approx(0.0).margin(1e-9));
        CHECK(glm::determinant(glm::dmat3(current)) == Catch::Approx(1.0).margin(1e-9));
        previous = current;
    }
}

TEST_CASE("SplineSampler/VerticalSplineAvoidsGimbalLock")
{
    CADacomb::CAD::KernelSm              kernel;
    std::vector<glm::dvec3>              points = { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.0, 3.0, 0.5), glm::dvec3(0.0, 6.0, 0.0), glm::dvec3(0.0, 10.0, -0.5) };
    std::unique_ptr<CADacomb::CAD::Edge> spline = kernel.getCurveBuilder().createSpline(points, true, false);

    CADacomb::CAD::SplineSampler sampler;
    sampler.build(*spline, 128);

    glm::dmat4 previous = sampler.getTransform(0.0);
    for (int i = 1; i <= 40; i++)
    {
        double     progress = static_cast<double>(i) / 40.0;
        glm::dmat4 current  = sampler.getTransform(progress);
        CHECK(glm::dot(glm::dvec3(previous[0]), glm::dvec3(current[0])) > 0.9);
        CHECK(glm::determinant(glm::dmat3(current)) == Catch::Approx(1.0).margin(1e-9));
        previous = current;
    }
}

TEST_CASE("SplineSampler/NonUniformSplineArcLengthIsUniform")
{
    CADacomb::CAD::KernelSm              kernel;
    std::vector<glm::dvec3>              points = { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.2, 0.0, 0.0), glm::dvec3(0.4, 0.0, 0.0), glm::dvec3(10.0, 0.0, 0.0) };
    std::unique_ptr<CADacomb::CAD::Edge> spline = kernel.getCurveBuilder().createSpline(points, true, false);

    CADacomb::CAD::SplineSampler sampler;
    sampler.build(*spline, 256);

    CHECK(sampler.getLength() == Catch::Approx(10.0).margin(0.05));
    CHECK(sampler.getTransform(0.25)[3].x == Catch::Approx(2.5).margin(0.1));
    CHECK(sampler.getTransform(0.5)[3].x == Catch::Approx(5.0).margin(0.1));
    CHECK(sampler.getTransform(0.75)[3].x == Catch::Approx(7.5).margin(0.1));
}

TEST_CASE("SplineSampler/WirePolylineLengthAndCorner")
{
    CADacomb::CAD::KernelSm              kernel;
    std::vector<glm::dvec3>              points   = { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(4.0, 0.0, 0.0), glm::dvec3(4.0, 4.0, 0.0) };
    std::unique_ptr<CADacomb::CAD::Wire> polyline = kernel.getCurveBuilder().createPolyline(points, false);

    CADacomb::CAD::SplineSampler sampler;
    sampler.build(*polyline, 16);

    CHECK(sampler.getLength() == Catch::Approx(8.0).margin(1e-6));

    glm::dmat4 corner = sampler.getTransform(0.5);
    CHECK(corner[3].x == Catch::Approx(4.0).margin(1e-6));
    CHECK(corner[3].y == Catch::Approx(0.0).margin(1e-6));
    CHECK(sampler.findClosestProgress(glm::dvec3(4.0, 2.0, 3.0)) == Catch::Approx(0.75).margin(1e-3));
}
#endif
