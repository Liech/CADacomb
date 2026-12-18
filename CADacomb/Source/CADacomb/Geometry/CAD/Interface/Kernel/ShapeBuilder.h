#pragma once

#include "CADacomb/Geometry/CAD/Interface/Topology/Shape.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Solid.h"
#include <glm/glm.hpp>
#include <memory>
#include <vector>

namespace CADacomb::CAD
{
    // Builds B-Rep solids and trimmed analytical or B-Spline faces.
    class ShapeBuilder
    {
      public:
        ShapeBuilder();
        virtual ~ShapeBuilder();

        virtual std::unique_ptr<Solid> createBox(const glm::dvec3& minCorner, const glm::dvec3& dimensions) const       = 0;
        virtual std::unique_ptr<Solid> createCylinder(const glm::dvec3& baseCenter, double radius, double height) const = 0;

        virtual std::unique_ptr<Shape> createPlanarFace(const glm::dvec3& planeOrigin, const glm::dvec3& planeNormal, const std::vector<std::vector<glm::dvec3>>& loops) const                  = 0;
        virtual std::unique_ptr<Shape> createBSplineFace(size_t numRows, size_t numCols, const std::vector<glm::dvec3>& controlPoints, const std::vector<std::vector<glm::dvec3>>& loops) const = 0;
        virtual std::unique_ptr<Shape> createCylindricalFace(const glm::dvec3&                           origin,
                                                             const glm::dvec3&                           axis,
                                                             double                                      radius,
                                                             double                                      height,
                                                             const std::vector<std::vector<glm::dvec3>>& loops) const                                                                           = 0;
        virtual std::unique_ptr<Shape> createConicalFace(const glm::dvec3&                           origin,
                                                         const glm::dvec3&                           axis,
                                                         double                                      botRadius,
                                                         double                                      topRadius,
                                                         double                                      height,
                                                         const std::vector<std::vector<glm::dvec3>>& loops) const                                                                               = 0;
        virtual std::unique_ptr<Shape> createSphericalFace(const glm::dvec3& center, double radius, const std::vector<std::vector<glm::dvec3>>& loops) const                                    = 0;
    };
}
