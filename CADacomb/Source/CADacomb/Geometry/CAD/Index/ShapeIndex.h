#pragma once

#include "CADacomb/Geometry/CAD/Interface/Topology/Shape.h"
#include <glm/glm.hpp>
#include <vector>

namespace CADacomb::CAD
{
    class Edge;
    class Vertex;

    // Flat polyline/position index over all edges and vertices of a shape, deduplicated by stable IDs.
    class ShapeIndex final
    {
      public:
        ShapeIndex();
        virtual ~ShapeIndex();

        void build(const Shape& shape);

        size_t                         getEdgeCount() const;
        size_t                         getVertexCount() const;
        long                           getEdgeId(size_t edgeIndex) const;
        long                           getVertexId(size_t vertexIndex) const;
        const std::vector<glm::dvec3>& getEdgePolyline(size_t edgeIndex) const;
        const glm::dvec3&              getVertexPosition(size_t vertexIndex) const;

      private:
        void collectShape(const Shape& shape);
        void collectEdge(const Edge& edge);
        void collectVertex(const Vertex& vertex);

        std::vector<long>                    edgeIds;
        std::vector<std::vector<glm::dvec3>> edgePolylines;
        std::vector<long>                    vertexIds;
        std::vector<glm::dvec3>              vertexPositions;
    };
}