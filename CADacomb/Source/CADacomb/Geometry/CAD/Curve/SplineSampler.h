#pragma once

#include "CADacomb/Geometry/CAD/Interface/Topology/Edge.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Wire.h"

#include <cstddef>
#include <glm/glm.hpp>
#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb::CAD
{
    // Samples an Edge or Wire by arc length and evaluates twist-free 3D transforms along it.
    class SplineSampler
    {
      public:
        SplineSampler();
        virtual ~SplineSampler();

        void build(const Edge& edge, size_t sampleCount = 128);
        void build(const Wire& wire, size_t samplesPerEdge = 64);

        double                         getLength() const;
        const std::vector<glm::dvec3>& getPositions() const;
        glm::dmat4                     getTransform(double progress, double twistRadians = 0.0) const;
        double                         findClosestProgress(const glm::dvec3& point) const;
        SplineSampler                  slice(double startProgress, double endProgress) const;

        nlohmann::json toJson() const;
        void           fromJson(const nlohmann::json& json);

      private:
        void       clear();
        void       sampleEdge(const Edge& edge, size_t sampleCount);
        void       appendSample(const glm::dvec3& position, const glm::dvec3& tangent);
        glm::dvec3 computeInitialNormal(const glm::dvec3& tangent) const;
        glm::dvec3 transportNormalDoubleReflection(size_t previousIndex, const glm::dvec3& nextPosition, const glm::dvec3& nextTangent) const;
        glm::dvec3 normalizeOrFallback(const glm::dvec3& vector, const glm::dvec3& fallback) const;
        size_t     findSegmentIndex(double clampedArcLength) const;
        glm::dmat4 buildMatrix(const glm::dvec3& position, const glm::dvec3& tangent, const glm::dvec3& normal, double twistRadians) const;

        std::vector<glm::dvec3> positions;
        std::vector<glm::dvec3> tangents;
        std::vector<glm::dvec3> normals;
        std::vector<double>     arcLengths;
        double                  totalLength;
    };
}
