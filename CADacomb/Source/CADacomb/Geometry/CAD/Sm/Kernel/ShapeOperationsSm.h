#pragma once

#include "CADacomb/Geometry/CAD/Interface/Kernel/ShapeOperations.h"

class SmBrep;

namespace CADacomb::CAD
{
    // SMLib-backed topological, boolean, and face extrusion operations.
    class ShapeOperationsSm final : public ShapeOperations
    {
      public:
        ShapeOperationsSm();
        virtual ~ShapeOperationsSm();

        std::unique_ptr<Shape> mergeShapes(const std::vector<const Shape*>& shapes) const override;
        std::unique_ptr<Shape> stitch(const Shape& shape, double tolerance, bool tryMakeSolid) const override;
        void                   unifyNormals(Shape& shape) const override;

        std::unique_ptr<Shape> booleanUnion(const Shape& shapeA, const Shape& shapeB) const override;
        std::unique_ptr<Shape> booleanDifference(const Shape& shapeA, const Shape& shapeB) const override;
        std::unique_ptr<Shape> booleanIntersection(const Shape& shapeA, const Shape& shapeB) const override;
        std::unique_ptr<Shape> extrudeFaces(const Shape& shape, const std::vector<size_t>& faceIndices, double distance) const override;

      private:
        SmBrep* copyBrepFromShape(const Shape& shape) const;
    };
}
