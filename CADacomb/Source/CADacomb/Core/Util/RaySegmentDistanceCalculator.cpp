#include "RaySegmentDistanceCalculator.h"

#include <algorithm>
#include <cmath>

namespace CADacomb
{
    RaySegmentDistanceCalculator::RaySegmentDistanceCalculator() {}

    RaySegmentDistanceCalculator::~RaySegmentDistanceCalculator() {}

    double RaySegmentDistanceCalculator::raySegmentDistance(const Ray& ray, const glm::dvec3& segA, const glm::dvec3& segB, double& outRayT, glm::dvec3& outClosestSegPoint)
    {
        glm::dvec3 u = ray.getDirection();
        glm::dvec3 v = segB - segA;
        glm::dvec3 w = ray.getOrigin() - segA;

        double a = glm::dot(u, u);
        double b = glm::dot(u, v);
        double c = glm::dot(v, v);
        double d = glm::dot(u, w);
        double e = glm::dot(v, w);
        double D = a * c - b * b;

        double sN = 0.0;
        double sD = D;
        double tN = 0.0;
        double tD = D;

        if (D < 1e-12)
        {
            sN = 0.0;
            sD = 1.0;
            tN = e;
            tD = c;
        }
        else
        {
            sN = (b * e - c * d);
            tN = (a * e - b * d);
            if (sN < 0.0)
            {
                sN = 0.0;
                tN = e;
                tD = c;
            }
        }

        if (tN < 0.0)
        {
            tN = 0.0;
            if (-d < 0.0)
            {
                sN = 0.0;
            }
            else
            {
                sN = -d;
                sD = a;
            }
        }
        else if (tN > tD)
        {
            tN = tD;
            if ((-d + b) < 0.0)
            {
                sN = 0.0;
            }
            else
            {
                sN = (-d + b);
                sD = a;
            }
        }

        double sc = (std::abs(sN) < 1e-12) ? 0.0 : (sN / sD);
        double tc = (std::abs(tN) < 1e-12) ? 0.0 : (tN / tD);
        if (sc < 0.0)
        {
            sc = 0.0;
        }
        tc = std::clamp(tc, 0.0, 1.0);

        outRayT            = sc;
        outClosestSegPoint = segA + tc * v;
        glm::dvec3 rayPt   = ray.getOrigin() + sc * u;
        return glm::length(rayPt - outClosestSegPoint);
    }
}