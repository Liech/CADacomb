#include "ShapeIndex.h"

#include "CADacomb/Geometry/CAD/Interface/CurveType.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Edge.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Vertex.h"
#include <utility>

namespace CADacomb::CAD
{
    ShapeIndex::ShapeIndex() {}

    ShapeIndex::~ShapeIndex() {}

    void ShapeIndex::build(const Shape& shape)
    {
        edgeIds.clear();
        edgePolylines.clear();
        vertexIds.clear();
        vertexPositions.clear();

        collectShape(shape);
    }

    size_t ShapeIndex::getEdgeCount() const
    {
        return edgeIds.size();
    }

    size_t ShapeIndex::getVertexCount() const
    {
        return vertexIds.size();
    }

    long ShapeIndex::getEdgeId(size_t edgeIndex) const
    {
        return edgeIds[edgeIndex];
    }

    long ShapeIndex::getVertexId(size_t vertexIndex) const
    {
        return vertexIds[vertexIndex];
    }

    const std::vector<glm::dvec3>& ShapeIndex::getEdgePolyline(size_t edgeIndex) const
    {
        return edgePolylines[edgeIndex];
    }

    const glm::dvec3& ShapeIndex::getVertexPosition(size_t vertexIndex) const
    {
        return vertexPositions[vertexIndex];
    }

    void ShapeIndex::collectShape(const Shape& shape)
    {
        if (const auto* edge = dynamic_cast<const Edge*>(&shape))
        {
            collectEdge(*edge);
        }

        if (const auto* vertex = dynamic_cast<const Vertex*>(&shape))
        {
            collectVertex(*vertex);
        }

        for (const auto& child : shape.getChildren())
        {
            collectShape(*child);
        }
    }

    void ShapeIndex::collectEdge(const Edge& edge)
    {
        long stableId = edge.getStableId();
        for (size_t i = 0; i < edgeIds.size(); i++)
        {
            if (edgeIds[i] == stableId)
            {
                return;
            }
        }

        std::pair<double, double> parameterRange = edge.getParameterRange();
        size_t                    segments       = (edge.getCurveType() == CurveType::Line) ? 1 : 24;
        double                    parameterSpan  = parameterRange.second - parameterRange.first;

        std::vector<glm::dvec3> polyline;
        polyline.reserve(segments + 1);
        for (size_t i = 0; i <= segments; i++)
        {
            double parameter = parameterRange.first + parameterSpan * (static_cast<double>(i) / static_cast<double>(segments));
            polyline.push_back(edge.evaluatePoint(parameter));
        }

        edgeIds.push_back(stableId);
        edgePolylines.push_back(std::move(polyline));
    }

    void ShapeIndex::collectVertex(const Vertex& vertex)
    {
        long stableId = vertex.getStableId();
        for (size_t i = 0; i < vertexIds.size(); i++)
        {
            if (vertexIds[i] == stableId)
            {
                return;
            }
        }

        vertexIds.push_back(stableId);
        vertexPositions.push_back(vertex.getPosition());
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Geometry/CAD/Interface/Topology/Edge.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Face.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Shell.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Vertex.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Wire.h"
#include "CADacomb/Geometry/CAD/Sm/Topology/SolidSm.h"
#include <SmApiPrimitives.h>
#include <catch2/catch_test_macros.hpp>
#include <set>

TEST_CASE("ShapeIndex/BoxYieldsTwelveUniqueEdgesAndEightUniqueVertices")
{
    SmBrep* brep = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateBox(SmVector3d(0, 0, 0), 10, 10, 10, brep));

    CADacomb::CAD::SolidSm    solid(brep);
    CADacomb::CAD::ShapeIndex index;
    index.build(solid);

    CHECK(index.getEdgeCount() == 12);
    CHECK(index.getVertexCount() == 8);

    std::set<long>          treeEdgeIds;
    std::set<long>          treeVertexIds;
    std::vector<glm::dvec3> treeVertexPositions;
    for (const std::unique_ptr<CADacomb::CAD::Shell>& shell : solid.getShells())
    {
        for (const std::unique_ptr<CADacomb::CAD::Face>& face : shell->getFaces())
        {
            for (const std::unique_ptr<CADacomb::CAD::Wire>& wire : face->getWires())
            {
                for (const std::unique_ptr<CADacomb::CAD::Edge>& edge : wire->getEdges())
                {
                    treeEdgeIds.insert(edge->getStableId());

                    std::unique_ptr<CADacomb::CAD::Vertex> start = edge->getStart();
                    std::unique_ptr<CADacomb::CAD::Vertex> end   = edge->getEnd();
                    treeVertexIds.insert(start->getStableId());
                    treeVertexIds.insert(end->getStableId());
                    treeVertexPositions.push_back(start->getPosition());
                    treeVertexPositions.push_back(end->getPosition());
                }
            }
        }
    }
    REQUIRE(treeEdgeIds.size() == 12);
    REQUIRE(treeVertexIds.size() == 8);

    std::set<long> indexEdgeIds;
    for (size_t i = 0; i < index.getEdgeCount(); i++)
    {
        indexEdgeIds.insert(index.getEdgeId(i));
        CHECK(index.getEdgePolyline(i).size() == 2);
    }
    CHECK(indexEdgeIds == treeEdgeIds);

    std::set<long> indexVertexIds;
    for (size_t i = 0; i < index.getVertexCount(); i++)
    {
        indexVertexIds.insert(index.getVertexId(i));
        bool positionFoundInTree = false;
        for (const glm::dvec3& treePosition : treeVertexPositions)
        {
            if (index.getVertexPosition(i) == treePosition)
            {
                positionFoundInTree = true;
                break;
            }
        }
        CHECK(positionFoundInTree);
    }
    CHECK(indexVertexIds == treeVertexIds);
}

TEST_CASE("ShapeIndex/BuildIsDeterministic")
{
    SmBrep* brep = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateBox(SmVector3d(0, 0, 0), 10, 10, 10, brep));

    CADacomb::CAD::SolidSm solid(brep);

    CADacomb::CAD::ShapeIndex firstIndex;
    firstIndex.build(solid);

    CADacomb::CAD::ShapeIndex secondIndex;
    secondIndex.build(solid);

    REQUIRE(firstIndex.getEdgeCount() == secondIndex.getEdgeCount());
    REQUIRE(firstIndex.getVertexCount() == secondIndex.getVertexCount());

    for (size_t i = 0; i < firstIndex.getEdgeCount(); i++)
    {
        CHECK(firstIndex.getEdgeId(i) == secondIndex.getEdgeId(i));
        CHECK(firstIndex.getEdgePolyline(i) == secondIndex.getEdgePolyline(i));
    }
    for (size_t i = 0; i < firstIndex.getVertexCount(); i++)
    {
        CHECK(firstIndex.getVertexId(i) == secondIndex.getVertexId(i));
        CHECK(firstIndex.getVertexPosition(i) == secondIndex.getVertexPosition(i));
    }
}

TEST_CASE("ShapeIndex/CylinderKeepsClosedCircleEdgeAsSingleEntry")
{
    SmBrep* brep = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateCylinder(SmVector3d(0, 0, 0), 5, 10, brep));

    CADacomb::CAD::SolidSm    solid(brep);
    CADacomb::CAD::ShapeIndex index;
    index.build(solid);

    long closedCircleEdgeId = 0;
    for (const std::unique_ptr<CADacomb::CAD::Shell>& shell : solid.getShells())
    {
        for (const std::unique_ptr<CADacomb::CAD::Face>& face : shell->getFaces())
        {
            for (const std::unique_ptr<CADacomb::CAD::Wire>& wire : face->getWires())
            {
                for (const std::unique_ptr<CADacomb::CAD::Edge>& edge : wire->getEdges())
                {
                    std::unique_ptr<CADacomb::CAD::Vertex> start = edge->getStart();
                    std::unique_ptr<CADacomb::CAD::Vertex> end   = edge->getEnd();
                    if (start->getStableId() == end->getStableId())
                    {
                        closedCircleEdgeId = edge->getStableId();
                    }
                }
            }
        }
    }
    REQUIRE(closedCircleEdgeId != 0);

    size_t entryCount = 0;
    for (size_t i = 0; i < index.getEdgeCount(); i++)
    {
        if (index.getEdgeId(i) != closedCircleEdgeId)
        {
            continue;
        }
        entryCount++;
        const std::vector<glm::dvec3>& polyline = index.getEdgePolyline(i);
        CHECK(polyline.size() == 25);
        CHECK(glm::length(polyline.front() - polyline.back()) < 1e-9);
    }
    CHECK(entryCount == 1);
}
#endif