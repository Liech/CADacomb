#pragma once

#include "Face.h"
#include "HalfEdgeElement.h"
#include "Vertex.h"

#include <cassert>
#include <cstdint>
#include <glm/glm.hpp>
#include <vector>

namespace CADacomb
{
    const int64_t SafeNull = -1;

    class HalfEdgeMesh final
    {
      public:
        std::vector<Vertex>   vertices;
        std::vector<Face>     faces;
        std::vector<HalfEdge> half_edges;

        int64_t source(int64_t e) const
        {
#ifndef NDEBUG
            assert(e >= 0 && e < half_edges.size());
#endif
            int64_t tw = half_edges[e].twin;
            if (tw == SafeNull)
                return SafeNull;

#ifndef NDEBUG
            assert(tw >= 0 && tw < half_edges.size());
#endif
            return half_edges[tw].target_vertex;
        }

        int64_t next(int64_t e) const
        {
#ifndef NDEBUG
            assert(e >= 0 && e < half_edges.size());
#endif
            return half_edges[e].next;
        }
        int64_t twin(int64_t e) const
        {
#ifndef NDEBUG
            assert(e >= 0 && e < half_edges.size());
#endif
            return half_edges[e].twin;
        }
    };
}