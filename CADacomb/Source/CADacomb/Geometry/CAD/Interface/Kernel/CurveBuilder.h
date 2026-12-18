#pragma once

#include "CADacomb/Geometry/CAD/Interface/Topology/Edge.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Wire.h"
#include <glm/glm.hpp>
#include <memory>
#include <vector>

namespace CADacomb::CAD
{
    // Builds 3D curves and wires (lines, polylines, rectangles, circles, and freeform 3D splines).
    class CurveBuilder
    {
      public:
        CurveBuilder();
        virtual ~CurveBuilder();

        virtual std::unique_ptr<Edge> createLine(const glm::dvec3& start, const glm::dvec3& end) const                                                               = 0;
        virtual std::unique_ptr<Wire> createPolyline(const std::vector<glm::dvec3>& points, bool closed = false) const                                               = 0;
        virtual std::unique_ptr<Wire> createRectangle(const glm::dvec3& origin, const glm::dvec3& xAxis, const glm::dvec3& yAxis, double width, double height) const = 0;
        virtual std::unique_ptr<Wire> createCircle(const glm::dvec3& center, const glm::dvec3& normal, double radius) const                                          = 0;
        virtual std::unique_ptr<Edge> createSpline(const std::vector<glm::dvec3>& points, bool interpolate = true, bool closed = false) const                        = 0;
    };
}
