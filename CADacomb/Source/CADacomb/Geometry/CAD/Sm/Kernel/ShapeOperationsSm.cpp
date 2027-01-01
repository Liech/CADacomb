#include "ShapeOperationsSm.h"

#include "CADacomb/Geometry/CAD/Sm/Topology/SolidSm.h"
#include "SmPyError.h"
#include "ext_shared.h"
#include <SmApiBrep.h>
#include <SmApiGeneral.h>
#include <SmApiQueries.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace CADacomb::CAD
{
    ShapeOperationsSm::ShapeOperationsSm() {}

    ShapeOperationsSm::~ShapeOperationsSm() {}

    std::unique_ptr<Shape> ShapeOperationsSm::mergeShapes(const std::vector<const Shape*>& shapes) const
    {
        if (shapes.empty())
        {
            throw std::runtime_error("ShapeOperationsSm::mergeShapes: no shapes provided");
        }

        SmBrep* assembledBrep = copyBrepFromShape(*shapes[0]);
        for (size_t shapeIndex = 1; shapeIndex < shapes.size(); shapeIndex++)
        {
            const SolidSm& solid   = dynamic_cast<const SolidSm&>(*shapes[shapeIndex]);
            const SmBrep*  srcBrep = solid.getBrep();
            if (srcBrep == nullptr)
            {
                smlibpy::delete_brep(assembledBrep);
                throw std::runtime_error("ShapeOperationsSm::mergeShapes: null BRep in shape");
            }

            SmStatus status = assembledBrep->MergeBrep(*srcBrep, nullptr, nullptr, FALSE);
            if (status != SM_SUCCESS)
            {
                smlibpy::delete_brep(assembledBrep);
                SmPyRaise(status, "SmBrep::MergeBrep", __FILE__, __LINE__);
            }
        }

        return std::make_unique<SolidSm>(assembledBrep);
    }

    std::unique_ptr<Shape> ShapeOperationsSm::stitch(const Shape& shape, double tolerance, bool tryMakeSolid) const
    {
        SmBrep*   brep                = copyBrepFromShape(shape);
        ULONG     stitchedEdges       = 0;
        ULONG     laminaEdges         = 0;
        double    maxVertexGap        = 0.0;
        double    maxEdgeGap          = 0.0;
        SmBoolean makingManifoldSolid = tryMakeSolid ? TRUE : FALSE;
        SmStatus  status              = SmApiStitchAdvanced(brep, tolerance, TRUE, TRUE, makingManifoldSolid, FALSE, stitchedEdges, laminaEdges, maxVertexGap, maxEdgeGap);
        if (status != SM_SUCCESS)
        {
            smlibpy::delete_brep(brep);
            SmPyRaise(status, "SmApiStitchAdvanced", __FILE__, __LINE__);
        }

        if (tryMakeSolid && laminaEdges == 0)
        {
            SmBoolean producesSolid      = FALSE;
            ULONG     solidStitchedEdges = 0;
            double    solidVertexGap     = 0.0;
            double    solidEdgeGap       = 0.0;
            SmStatus  solidStatus        = SmApiStitchIntoSolid(brep, producesSolid, solidStitchedEdges, solidVertexGap, solidEdgeGap);
            if (solidStatus != SM_SUCCESS)
            {
                smlibpy::delete_brep(brep);
                SmPyRaise(solidStatus, "SmApiStitchIntoSolid", __FILE__, __LINE__);
            }
        }

        return std::make_unique<SolidSm>(brep);
    }

    void ShapeOperationsSm::unifyNormals(Shape& shape) const
    {
        SolidSm& solid = dynamic_cast<SolidSm&>(shape);
        SmBrep*  brep  = solid.getBrep();
        if (brep == nullptr)
        {
            return;
        }

        SmTArray<SmFace*> faces;
        brep->GetFaces(faces);
        if (faces.GetSize() == 0)
        {
            return;
        }

        SmTArray<SmFace*> flippedFaces;
        SmStatus          status = SmApiUnifyNormals(brep, faces[0], 8, flippedFaces);
        if (status != SM_SUCCESS)
        {
            SmPyRaise(status, "SmApiUnifyNormals", __FILE__, __LINE__);
        }
    }

    std::unique_ptr<Shape> ShapeOperationsSm::booleanUnion(const Shape& shapeA, const Shape& shapeB) const
    {
        SmBrep*  copyA      = copyBrepFromShape(shapeA);
        SmBrep*  copyB      = copyBrepFromShape(shapeB);
        SmBrep*  resultBrep = nullptr;
        SmStatus status     = SmApiBooleanUnion(copyA, copyB, resultBrep);
        if (status != SM_SUCCESS)
        {
            smlibpy::delete_brep(copyA);
            smlibpy::delete_brep(copyB);
            SmPyRaise(status, "SmApiBooleanUnion", __FILE__, __LINE__);
        }
        return std::make_unique<SolidSm>(resultBrep);
    }

    std::unique_ptr<Shape> ShapeOperationsSm::booleanDifference(const Shape& shapeA, const Shape& shapeB) const
    {
        SmBrep*  copyA      = copyBrepFromShape(shapeA);
        SmBrep*  copyB      = copyBrepFromShape(shapeB);
        SmBrep*  resultBrep = nullptr;
        SmStatus status     = SmApiBooleanDifference(copyA, copyB, resultBrep);
        if (status != SM_SUCCESS)
        {
            smlibpy::delete_brep(copyA);
            smlibpy::delete_brep(copyB);
            SmPyRaise(status, "SmApiBooleanDifference", __FILE__, __LINE__);
        }
        return std::make_unique<SolidSm>(resultBrep);
    }

    std::unique_ptr<Shape> ShapeOperationsSm::booleanIntersection(const Shape& shapeA, const Shape& shapeB) const
    {
        SmBrep*  copyA      = copyBrepFromShape(shapeA);
        SmBrep*  copyB      = copyBrepFromShape(shapeB);
        SmBrep*  resultBrep = nullptr;
        SmStatus status     = SmApiBooleanIntersection(copyA, copyB, resultBrep);
        if (status != SM_SUCCESS)
        {
            smlibpy::delete_brep(copyA);
            smlibpy::delete_brep(copyB);
            SmPyRaise(status, "SmApiBooleanIntersection", __FILE__, __LINE__);
        }
        return std::make_unique<SolidSm>(resultBrep);
    }

    std::unique_ptr<Shape> ShapeOperationsSm::extrudeFaces(const Shape& shape, const std::vector<size_t>& faceIndices, double distance) const
    {
        if (faceIndices.empty() || glm::abs(distance) < 1e-9)
        {
            return std::make_unique<SolidSm>(copyBrepFromShape(shape));
        }

        const SolidSm&    solid   = dynamic_cast<const SolidSm&>(shape);
        SmBrep*           srcBrep = solid.getBrep();
        SmTArray<SmFace*> allFaces;
        srcBrep->GetFaces(allFaces);

        std::vector<size_t> uniqueIndices;
        uniqueIndices.reserve(faceIndices.size());
        for (size_t idx : faceIndices)
        {
            if (idx < static_cast<size_t>(allFaces.GetSize()) && std::find(uniqueIndices.begin(), uniqueIndices.end(), idx) == uniqueIndices.end())
            {
                uniqueIndices.push_back(idx);
            }
        }

        if (uniqueIndices.empty())
        {
            return std::make_unique<SolidSm>(copyBrepFromShape(shape));
        }

        SmBrep* currentResult = copyBrepFromShape(shape);

        for (size_t faceIndex : uniqueIndices)
        {
            SmFace*    face    = allFaces[static_cast<ULONG>(faceIndex)];
            SmSurface* surface = face->GetSurface();
            SmExtent2d domain  = face->GetUVDomain();
            double     uMid    = 0.5 * (domain.GetUMin() + domain.GetUMax());
            double     vMid    = 0.5 * (domain.GetVMin() + domain.GetVMax());

            SmVector3d normal;
            SmStatus   normStatus = surface->EvaluateNormal(SmPoint2d(uMid, vMid), TRUE, TRUE, normal);
            if (normStatus != SM_SUCCESS)
            {
                smlibpy::delete_brep(currentResult);
                SmPyRaise(normStatus, "SmSurface::EvaluateNormal", __FILE__, __LINE__);
            }

            glm::dvec3 dir(normal.x, normal.y, normal.z);
            double     len = glm::length(dir);
            if (len < 1e-12)
            {
                continue;
            }
            dir /= len;

            SmFaceuse* fu1 = nullptr;
            SmFaceuse* fu2 = nullptr;
            face->GetFaceuses(fu1, fu2);
            SmRegion*  infRegion = srcBrep->GetInfiniteRegion();
            SmFaceuse* solidFu   = nullptr;
            if (fu1 != nullptr && fu1->GetShell() != nullptr && fu1->GetShell()->GetRegion() != infRegion)
            {
                solidFu = fu1;
            }
            else if (fu2 != nullptr && fu2->GetShell() != nullptr && fu2->GetShell()->GetRegion() != infRegion)
            {
                solidFu = fu2;
            }
            if (solidFu != nullptr && solidFu->GetOrientation() == SM_OT_SAME)
            {
                dir = -dir;
            }

            double     sweepDist = std::abs(distance);
            glm::dvec3 sweepDir  = (distance > 0.0) ? dir : -dir;

            SmBrep* faceBrep = smlibpy::copy_faces(srcBrep, { face });
            if (faceBrep == nullptr)
            {
                smlibpy::delete_brep(currentResult);
                throw std::runtime_error("ShapeOperationsSm::extrudeFaces: failed to copy face");
            }

            SmStatus sweepStatus = SmApiNonManifoldSweep(faceBrep, nullptr, SmVector3d(sweepDir.x, sweepDir.y, sweepDir.z), sweepDist, TRUE, FALSE, nullptr, nullptr, nullptr);
            if (sweepStatus != SM_SUCCESS)
            {
                smlibpy::delete_brep(faceBrep);
                smlibpy::delete_brep(currentResult);
                SmPyRaise(sweepStatus, "SmApiNonManifoldSweep", __FILE__, __LINE__);
            }

            SmBrep*  mergedBrep = nullptr;
            SmStatus boolStatus = (distance > 0.0) ? SmApiBooleanUnion(currentResult, faceBrep, mergedBrep) : SmApiBooleanDifference(currentResult, faceBrep, mergedBrep);
            if (boolStatus != SM_SUCCESS || mergedBrep == nullptr)
            {
                smlibpy::delete_brep(currentResult);
                smlibpy::delete_brep(faceBrep);
                SmPyRaise(boolStatus, (distance > 0.0) ? "SmApiBooleanUnion" : "SmApiBooleanDifference", __FILE__, __LINE__);
            }

            SmTArray<SmFace*> resultFaces;
            mergedBrep->GetFaces(resultFaces);
            if (resultFaces.GetSize() == 0)
            {
                smlibpy::delete_brep(mergedBrep);
                throw std::runtime_error("Extrusion would remove the entire solid");
            }

            currentResult = mergedBrep;
        }

        return std::make_unique<SolidSm>(currentResult);
    }

    SmBrep* ShapeOperationsSm::copyBrepFromShape(const Shape& shape) const
    {
        const SolidSm& solid  = dynamic_cast<const SolidSm&>(shape);
        SmBrep*        copied = nullptr;
        SmStatus       status = SmApiBrepCopy(solid.getBrep(), copied);
        if (status != SM_SUCCESS)
        {
            SmPyRaise(status, "SmApiBrepCopy", __FILE__, __LINE__);
        }
        return copied;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>
#include <SmApiPrimitives.h>
#include <SmAttribute.h>
#include <SmContext.h>
#include <SmEdge.h>
#include <SmFace.h>
#include <SmTopologySweep.h>
#include <SmTransSweepGeometry.h>
#include <SmVertex.h>
#include <new>

TEST_CASE("ShapeOperationsSm/SpikeBooleanUnionPreservesTagAttribute")
{
    SmBrep* brepA = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateBox(SmVector3d(0, 0, 0), 10, 10, 10, brepA));

    const SmContext& context = *brepA->GetContext();

    SmTArray<SmEdge*> taggedEdges;
    brepA->GetEdges(taggedEdges);
    for (ULONG i = 0; i < taggedEdges.GetSize(); i++)
    {
        taggedEdges[i]->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, 42));
    }

    SmTArray<SmVertex*> taggedVertices;
    brepA->GetVertices(taggedVertices);
    for (ULONG i = 0; i < taggedVertices.GetSize(); i++)
    {
        taggedVertices[i]->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, 42));
    }

    SmBrep* brepB = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateBox(SmVector3d(5, 5, 5), 10, 10, 10, brepB));

    SmBrep* result = nullptr;
    REQUIRE(SM_SUCCESS == SmApiBooleanUnion(brepA, brepB, result));

    auto countTagged = [](auto& entityArray, long primaryId)
    {
        ULONG total = entityArray.GetSize();
        ULONG tagged = 0;
        for (ULONG i = 0; i < total; i++)
        {
            SmTArray<SmAttribute*> attributes;
            entityArray[i]->GetAttributes(attributes);
            for (ULONG j = 0; j < attributes.GetSize(); j++)
            {
                SmTagAttribute* tag = dynamic_cast<SmTagAttribute*>(attributes[j]);
                if (tag != nullptr && tag->m_lPrimaryID == primaryId)
                {
                    tagged++;
                    break;
                }
            }
        }
        return std::pair<ULONG, ULONG>(tagged, total);
    };

    SmTArray<SmEdge*> resultEdges;
    result->GetEdges(resultEdges);
    auto edgeCounts = countTagged(resultEdges, 42);
    INFO("edges tagged after union: " << edgeCounts.first << " of " << edgeCounts.second);

    SmTArray<SmVertex*> resultVertices;
    result->GetVertices(resultVertices);
    auto vertexCounts = countTagged(resultVertices, 42);
    INFO("vertices tagged after union: " << vertexCounts.first << " of " << vertexCounts.second);

    REQUIRE(edgeCounts.first > 0);

    smlibpy::delete_brep(result);
}

TEST_CASE("ShapeOperationsSm/SpikeNonManifoldSweepPreservesTagAttribute")
{
    SmBrep* brep = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateBox(SmVector3d(0, 0, 0), 10, 10, 10, brep));

    const SmContext& context = *brep->GetContext();

    SmTArray<SmFace*> taggedFaces;
    brep->GetFaces(taggedFaces);
    for (ULONG i = 0; i < taggedFaces.GetSize(); i++)
    {
        taggedFaces[i]->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, 7));
    }

    SmTArray<SmEdge*> taggedEdges;
    brep->GetEdges(taggedEdges);
    for (ULONG i = 0; i < taggedEdges.GetSize(); i++)
    {
        taggedEdges[i]->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, 7));
    }

    SmTArray<SmVertex*> taggedVertices;
    brep->GetVertices(taggedVertices);
    for (ULONG i = 0; i < taggedVertices.GetSize(); i++)
    {
        taggedVertices[i]->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, 7));
    }

    REQUIRE(SM_SUCCESS == SmApiNonManifoldSweep(brep, nullptr, SmVector3d(0, 0, 1), 5, TRUE, FALSE, nullptr, nullptr, nullptr));

    auto countTagged = [](auto& entityArray, long primaryId)
    {
        ULONG total = entityArray.GetSize();
        ULONG tagged = 0;
        for (ULONG i = 0; i < total; i++)
        {
            SmTArray<SmAttribute*> attributes;
            entityArray[i]->GetAttributes(attributes);
            for (ULONG j = 0; j < attributes.GetSize(); j++)
            {
                SmTagAttribute* tag = dynamic_cast<SmTagAttribute*>(attributes[j]);
                if (tag != nullptr && tag->m_lPrimaryID == primaryId)
                {
                    tagged++;
                    break;
                }
            }
        }
        return std::pair<ULONG, ULONG>(tagged, total);
    };

    SmTArray<SmFace*> resultFaces;
    brep->GetFaces(resultFaces);
    auto faceCounts = countTagged(resultFaces, 7);
    INFO("faces tagged after sweep: " << faceCounts.first << " of " << faceCounts.second);

    SmTArray<SmEdge*> resultEdges;
    brep->GetEdges(resultEdges);
    auto edgeCounts = countTagged(resultEdges, 7);
    INFO("edges tagged after sweep: " << edgeCounts.first << " of " << edgeCounts.second);

    SmTArray<SmVertex*> resultVertices;
    brep->GetVertices(resultVertices);
    auto vertexCounts = countTagged(resultVertices, 7);
    INFO("vertices tagged after sweep: " << vertexCounts.first << " of " << vertexCounts.second);

    REQUIRE(faceCounts.first > 0);
    REQUIRE(vertexCounts.first > 0);

    smlibpy::delete_brep(brep);
}

TEST_CASE("ShapeOperationsSm/SpikeTopologySweepTagsSweptTopology")
{
    SmBrep* brep = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateBox(SmVector3d(0, 0, 0), 10, 10, 10, brep));

    const SmContext& context = *brep->GetContext();

    SmTArray<SmEdge*> originalEdges;
    brep->GetEdges(originalEdges);
    for (ULONG i = 0; i < originalEdges.GetSize(); i++)
    {
        originalEdges[i]->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, 7));
    }

    SmTArray<SmVertex*> originalVertices;
    brep->GetVertices(originalVertices);
    for (ULONG i = 0; i < originalVertices.GetSize(); i++)
    {
        originalVertices[i]->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, 7));
    }

    SmTranslationalSweepGeometry geometry(SmVector3d(0, 0, 5));
    SmTopologySweep              sweep(geometry, TRUE, FALSE, FALSE, FALSE, TRUE, 99);

    REQUIRE(SM_SUCCESS == sweep.DoSweep(brep, nullptr));

    REQUIRE(sweep.GetMapToHigher() != nullptr);
    REQUIRE(sweep.GetMapToSame() != nullptr);

    long activeTagID = 0;
    REQUIRE(sweep.GetTagging(activeTagID));
    INFO("sweep tag id: " << activeTagID);

    auto countTagged = [](auto& entityArray, long primaryId)
    {
        ULONG total = entityArray.GetSize();
        ULONG tagged = 0;
        for (ULONG i = 0; i < total; i++)
        {
            SmTArray<SmAttribute*> attributes;
            entityArray[i]->GetAttributes(attributes);
            for (ULONG j = 0; j < attributes.GetSize(); j++)
            {
                SmTagAttribute* tag = dynamic_cast<SmTagAttribute*>(attributes[j]);
                if (tag != nullptr && tag->m_lPrimaryID == primaryId)
                {
                    tagged++;
                    break;
                }
            }
        }
        return std::pair<ULONG, ULONG>(tagged, total);
    };

    SmTArray<SmFace*> resultFaces;
    brep->GetFaces(resultFaces);
    auto tag99Faces = countTagged(resultFaces, 99);
    auto tag7Faces  = countTagged(resultFaces, 7);
    INFO("faces with tag 99: " << tag99Faces.first << " of " << tag99Faces.second << ", faces with tag 7: " << tag7Faces.first);

    SmTArray<SmEdge*> resultEdges;
    brep->GetEdges(resultEdges);
    auto tag99Edges = countTagged(resultEdges, 99);
    auto tag7Edges  = countTagged(resultEdges, 7);
    INFO("edges with tag 99: " << tag99Edges.first << " of " << tag99Edges.second << ", edges with tag 7: " << tag7Edges.first);

    SmTArray<SmVertex*> resultVertices;
    brep->GetVertices(resultVertices);
    auto tag7Vertices = countTagged(resultVertices, 7);
    INFO("vertices with tag 7: " << tag7Vertices.first << " of " << resultVertices.GetSize());

    REQUIRE(tag7Faces.first > 0);

    smlibpy::delete_brep(brep);
}

TEST_CASE("ShapeOperationsSm/SpikeBrepCopyPreservesTagAttribute")
{
    SmBrep* brep = nullptr;
    REQUIRE(SM_SUCCESS == SmApiCreateBox(SmVector3d(0, 0, 0), 10, 10, 10, brep));

    const SmContext& context = *brep->GetContext();

    SmTArray<SmFace*> taggedFaces;
    brep->GetFaces(taggedFaces);
    for (ULONG i = 0; i < taggedFaces.GetSize(); i++)
    {
        taggedFaces[i]->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, 7));
    }

    SmTArray<SmEdge*> taggedEdges;
    brep->GetEdges(taggedEdges);
    for (ULONG i = 0; i < taggedEdges.GetSize(); i++)
    {
        taggedEdges[i]->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, 7));
    }

    SmTArray<SmVertex*> taggedVertices;
    brep->GetVertices(taggedVertices);
    for (ULONG i = 0; i < taggedVertices.GetSize(); i++)
    {
        taggedVertices[i]->AddAttribute(new (context) SmTagAttribute(SM_AI_TAG, 7));
    }

    SmBrep* copied = nullptr;
    REQUIRE(SM_SUCCESS == SmApiBrepCopy(brep, copied));

    auto countTagged = [](auto& entityArray, long primaryId)
    {
        ULONG total = entityArray.GetSize();
        ULONG tagged = 0;
        for (ULONG i = 0; i < total; i++)
        {
            SmTArray<SmAttribute*> attributes;
            entityArray[i]->GetAttributes(attributes);
            for (ULONG j = 0; j < attributes.GetSize(); j++)
            {
                SmTagAttribute* tag = dynamic_cast<SmTagAttribute*>(attributes[j]);
                if (tag != nullptr && tag->m_lPrimaryID == primaryId)
                {
                    tagged++;
                    break;
                }
            }
        }
        return std::pair<ULONG, ULONG>(tagged, total);
    };

    SmTArray<SmFace*> copiedFaces;
    copied->GetFaces(copiedFaces);
    auto faceCounts = countTagged(copiedFaces, 7);
    INFO("faces tagged after copy: " << faceCounts.first << " of " << faceCounts.second);

    SmTArray<SmEdge*> copiedEdges;
    copied->GetEdges(copiedEdges);
    auto edgeCounts = countTagged(copiedEdges, 7);
    INFO("edges tagged after copy: " << edgeCounts.first << " of " << edgeCounts.second);

    SmTArray<SmVertex*> copiedVertices;
    copied->GetVertices(copiedVertices);
    auto vertexCounts = countTagged(copiedVertices, 7);
    INFO("vertices tagged after copy: " << vertexCounts.first << " of " << vertexCounts.second);

    REQUIRE(faceCounts.first > 0);
    REQUIRE(edgeCounts.first > 0);
    REQUIRE(vertexCounts.first > 0);

    smlibpy::delete_brep(copied);
    smlibpy::delete_brep(brep);
}
#endif
