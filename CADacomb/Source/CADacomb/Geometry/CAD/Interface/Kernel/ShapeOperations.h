#pragma once

#include "CADacomb/Geometry/CAD/Interface/Topology/Shape.h"
#include <memory>
#include <vector>

namespace CADacomb::CAD
{
    // Performs topological, boolean, and modeling operations on B-Rep shapes.
    class ShapeOperations
    {
      public:
        ShapeOperations();
        virtual ~ShapeOperations();

        virtual std::unique_ptr<Shape> mergeShapes(const std::vector<const Shape*>& shapes) const            = 0;
        virtual std::unique_ptr<Shape> stitch(const Shape& shape, double tolerance, bool tryMakeSolid) const = 0;
        virtual void                   unifyNormals(Shape& shape) const                                      = 0;

        virtual std::unique_ptr<Shape> booleanUnion(const Shape& shapeA, const Shape& shapeB) const                                    = 0;
        virtual std::unique_ptr<Shape> booleanDifference(const Shape& shapeA, const Shape& shapeB) const                               = 0;
        virtual std::unique_ptr<Shape> booleanIntersection(const Shape& shapeA, const Shape& shapeB) const                             = 0;
        virtual std::unique_ptr<Shape> extrudeFaces(const Shape& shape, const std::vector<size_t>& faceIndices, double distance) const = 0;
    };
}
