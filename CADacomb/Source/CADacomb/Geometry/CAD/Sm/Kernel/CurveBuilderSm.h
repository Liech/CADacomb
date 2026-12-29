#pragma once

#include "CADacomb/Geometry/CAD/Interface/Kernel/CurveBuilder.h"

class SmCurve;

namespace CADacomb::CAD
{
    // SMLib-backed builder for 3D lines, polylines, rectangles, circles, and freeform 3D B-Spline curves.
    class CurveBuilderSm final : public CurveBuilder
    {
      public:
        CurveBuilderSm();
        virtual ~CurveBuilderSm();

        std::unique_ptr<Edge> createLine(const glm::dvec3& start, const glm::dvec3& end) const override;
        std::unique_ptr<Wire> createPolyline(const std::vector<glm::dvec3>& points, bool closed = false) const override;
        std::unique_ptr<Wire> createRectangle(const glm::dvec3& origin, const glm::dvec3& xAxis, const glm::dvec3& yAxis, double width, double height) const override;
        std::unique_ptr<Wire> createCircle(const glm::dvec3& center, const glm::dvec3& normal, double radius) const override;
        std::unique_ptr<Edge> createSpline(const std::vector<glm::dvec3>& points, bool interpolate = true, bool closed = false) const override;

      private:
        std::unique_ptr<Edge> wrapSingleCurveAsEdge(SmCurve* curve, bool closed) const;
    };
}
