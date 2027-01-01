#pragma once

#include "CADacomb/Geometry/CAD/Interface/Orientation.h"
#include "CADacomb/Geometry/CAD/Interface/SurfaceType.h"
#include "Shape.h"
#include <memory>
#include <vector>

namespace CADacomb::CAD
{
    class Wire;
}

namespace CADacomb::CAD
{
    class Face : public Shape
    {
      public:
        Face();
        virtual ~Face();

        virtual double      getSurfaceArea() const = 0;
        virtual SurfaceType getSurfaceType() const = 0;
        virtual Orientation getOrientation() const = 0;

        virtual long getStableId() const = 0;

        virtual std::vector<std::unique_ptr<Wire>> getWires() const = 0;

        virtual std::pair<glm::dvec2, glm::dvec2> getUVBounds() const                                          = 0;
        virtual glm::dvec3                        evaluatePoint(double uParameter, double vParameter) const    = 0;
        virtual glm::dvec3                        evaluateNormal(double uParameter, double vParameter) const   = 0;
        virtual std::pair<glm::dvec3, glm::dvec3> evaluateTangents(double uParameter, double vParameter) const = 0;
    };
}
