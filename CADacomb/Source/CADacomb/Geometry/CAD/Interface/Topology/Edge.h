#pragma once

#include "CADacomb/Geometry/CAD/Interface/CurveType.h"
#include "CADacomb/Geometry/CAD/Interface/Orientation.h"
#include "Shape.h"
#include <memory>

namespace CADacomb::CAD
{
    class Vertex;
}

namespace CADacomb::CAD
{
    class Edge : public Shape
    {
      public:
        Edge();
        virtual ~Edge();

        virtual CurveType   getCurveType() const   = 0;
        virtual Orientation getOrientation() const = 0;

        virtual long getStableId() const = 0;

        virtual std::unique_ptr<Vertex> getStart() const = 0;
        virtual std::unique_ptr<Vertex> getEnd() const   = 0;

        virtual double                    getLength() const                       = 0;
        virtual std::pair<double, double> getParameterRange() const               = 0;
        virtual glm::dvec3                evaluatePoint(double parameter) const   = 0;
        virtual glm::dvec3                evaluateTangent(double parameter) const = 0;
    };
}
