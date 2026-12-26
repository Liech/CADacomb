#pragma once

#include <glm/glm.hpp>

namespace CADacomb
{
    // Sampled point and rotation-minimizing frame along a curve for SDF evaluation.
    struct SdfCurveFrame
    {
        glm::dvec3 point     = glm::dvec3(0.0);
        glm::dvec3 right     = glm::dvec3(1.0, 0.0, 0.0);
        glm::dvec3 up        = glm::dvec3(0.0, 1.0, 0.0);
        double     arcLength = 0.0;
    };
}
