#pragma once

#include "HalfEdge.h"
#include <memory>

namespace CADacomb
{
    class Triangulation;
}

namespace CADacomb
{
    class mesh2halfedge
    {
      public:
        static std::unique_ptr<HalfEdgeMesh>  convert(const Triangulation&);
        static std::unique_ptr<Triangulation> convert(const HalfEdgeMesh&);
    };
}