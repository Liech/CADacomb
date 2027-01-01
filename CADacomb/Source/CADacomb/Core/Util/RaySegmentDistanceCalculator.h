#pragma once

#include "CADacomb/Core/Util/Ray.h"
#include <glm/glm.hpp>

namespace CADacomb
{
    // Ray-to-segment distance query for picking. Stateless, all methods static.
    class RaySegmentDistanceCalculator final
    {
      public:
        RaySegmentDistanceCalculator();
        virtual ~RaySegmentDistanceCalculator();

        static double raySegmentDistance(const Ray& ray, const glm::dvec3& segA, const glm::dvec3& segB, double& outRayT, glm::dvec3& outClosestSegPoint);
    };
}