#include "TopologyIdsSm.h"

#include <SmAttribute.h>
#include <SmBrep.h>
#include <SmContext.h>
#include <SmEdge.h>
#include <SmFace.h>
#include <SmTArray.h>
#include <SmTopology.h>
#include <SmVertex.h>
#include <algorithm>
#include <new>

namespace CADacomb::CAD
{
    TopologyIdsSm::TopologyIdsSm() {}

    TopologyIdsSm::~TopologyIdsSm() {}

    void TopologyIdsSm::stamp(SmBrep* brep)
    {
        const SmContext& context = *brep->GetContext();

        SmTArray<SmFace*>   faces;
        SmTArray<SmEdge*>   edges;
        SmTArray<SmVertex*> vertices;
        brep->GetFaces(faces);
        brep->GetEdges(edges);
        brep->GetVertices(vertices);

        long maxExistingId = 0;
        for (ULONG faceIndex = 0; faceIndex < faces.GetSize(); faceIndex++)
        {
            maxExistingId = std::max(maxExistingId, readStableId(faces[faceIndex]));
        }
        for (ULONG edgeIndex = 0; edgeIndex < edges.GetSize(); edgeIndex++)
        {
            maxExistingId = std::max(maxExistingId, readStableId(edges[edgeIndex]));
        }
        for (ULONG vertexIndex = 0; vertexIndex < vertices.GetSize(); vertexIndex++)
        {
            maxExistingId = std::max(maxExistingId, readStableId(vertices[vertexIndex]));
        }

        long nextStableId = maxExistingId + 1;
        for (ULONG faceIndex = 0; faceIndex < faces.GetSize(); faceIndex++)
        {
            nextStableId = stampEntity(faces[faceIndex], context, nextStableId);
        }
        for (ULONG edgeIndex = 0; edgeIndex < edges.GetSize(); edgeIndex++)
        {
            nextStableId = stampEntity(edges[edgeIndex], context, nextStableId);
        }
        for (ULONG vertexIndex = 0; vertexIndex < vertices.GetSize(); vertexIndex++)
        {
            nextStableId = stampEntity(vertices[vertexIndex], context, nextStableId);
        }
    }

    long TopologyIdsSm::readStableId(const SmTopology* topology)
    {
        SmTArray<SmAttribute*> attributes;
        topology->GetAttributes(attributes);
        for (ULONG attributeIndex = 0; attributeIndex < attributes.GetSize(); attributeIndex++)
        {
            SmTagAttribute* tag = dynamic_cast<SmTagAttribute*>(attributes[attributeIndex]);
            if (tag != nullptr)
            {
                return tag->m_lPrimaryID;
            }
        }
        return 0;
    }

    long TopologyIdsSm::stampEntity(SmTopology* entity, const SmContext& context, long nextStableId)
    {
        if (readStableId(entity) != 0)
        {
            return nextStableId;
        }

        entity->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, nextStableId));
        return nextStableId + 1;
    }
}

#ifdef ISTESTPROJECT
#include "ext_shared.h"
#include <SmApiPrimitives.h>
#include <catch2/catch_test_macros.hpp>
#include <set>
#include <vector>

TEST_CASE("TopologyIdsSm/StampAssignsUniqueNonZeroIds")
{
    SmBrep* brep = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateBox(SmVector3d(0, 0, 0), 10, 10, 10, brep));

    CADacomb::CAD::TopologyIdsSm::stamp(brep);

    std::set<long> allIds;
    auto           collectIds = [&allIds](auto& entities)
    {
        for (ULONG i = 0; i < entities.GetSize(); i++)
        {
            long id = CADacomb::CAD::TopologyIdsSm::readStableId(entities[i]);
            REQUIRE(id != 0);
            allIds.insert(id);
        }
    };

    SmTArray<SmFace*> faces;
    brep->GetFaces(faces);
    collectIds(faces);

    SmTArray<SmEdge*> edges;
    brep->GetEdges(edges);
    collectIds(edges);

    SmTArray<SmVertex*> vertices;
    brep->GetVertices(vertices);
    collectIds(vertices);

    REQUIRE(faces.GetSize() == 6);
    REQUIRE(edges.GetSize() == 12);
    REQUIRE(vertices.GetSize() == 8);
    REQUIRE(allIds.size() == faces.GetSize() + edges.GetSize() + vertices.GetSize());

    smlibpy::delete_brep(brep);
}

TEST_CASE("TopologyIdsSm/StampPreservesExistingTagsAndCountsOn")
{
    SmBrep* brep = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateBox(SmVector3d(0, 0, 0), 10, 10, 10, brep));

    const SmContext& context = *brep->GetContext();

    SmTArray<SmEdge*> edges;
    brep->GetEdges(edges);
    for (ULONG i = 0; i < edges.GetSize(); i++)
    {
        edges[i]->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, 42));
    }

    CADacomb::CAD::TopologyIdsSm::stamp(brep);

    for (ULONG i = 0; i < edges.GetSize(); i++)
    {
        REQUIRE(CADacomb::CAD::TopologyIdsSm::readStableId(edges[i]) == 42);
    }

    SmTArray<SmFace*> faces;
    brep->GetFaces(faces);
    for (ULONG i = 0; i < faces.GetSize(); i++)
    {
        REQUIRE(CADacomb::CAD::TopologyIdsSm::readStableId(faces[i]) > 42);
    }

    SmTArray<SmVertex*> vertices;
    brep->GetVertices(vertices);
    for (ULONG i = 0; i < vertices.GetSize(); i++)
    {
        REQUIRE(CADacomb::CAD::TopologyIdsSm::readStableId(vertices[i]) > 42);
    }

    smlibpy::delete_brep(brep);
}

TEST_CASE("TopologyIdsSm/StampIsIdempotent")
{
    SmBrep* brep = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateBox(SmVector3d(0, 0, 0), 10, 10, 10, brep));

    CADacomb::CAD::TopologyIdsSm::stamp(brep);

    auto collectIds = [](auto& entities)
    {
        std::vector<long> ids;
        for (ULONG i = 0; i < entities.GetSize(); i++)
        {
            ids.push_back(CADacomb::CAD::TopologyIdsSm::readStableId(entities[i]));
        }
        return ids;
    };

    SmTArray<SmFace*> faces;
    brep->GetFaces(faces);
    SmTArray<SmEdge*> edges;
    brep->GetEdges(edges);
    SmTArray<SmVertex*> vertices;
    brep->GetVertices(vertices);

    std::vector<long> facesBefore    = collectIds(faces);
    std::vector<long> edgesBefore    = collectIds(edges);
    std::vector<long> verticesBefore = collectIds(vertices);

    CADacomb::CAD::TopologyIdsSm::stamp(brep);

    REQUIRE(collectIds(faces) == facesBefore);
    REQUIRE(collectIds(edges) == edgesBefore);
    REQUIRE(collectIds(vertices) == verticesBefore);

    smlibpy::delete_brep(brep);
}
#endif