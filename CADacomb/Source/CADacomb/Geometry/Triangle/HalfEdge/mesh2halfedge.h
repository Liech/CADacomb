#pragma once

#include "CADacomb/Geometry/Triangle/Triangulation.h"
#include "HalfEdge.h"
#include <memory>

namespace CADacomb
{
    class mesh2halfedge
    {
      public:
        static std::unique_ptr<HalfEdgeMesh>  convert(const Triangulation&);
        static std::unique_ptr<Triangulation> convert(const HalfEdgeMesh&);
    };
}