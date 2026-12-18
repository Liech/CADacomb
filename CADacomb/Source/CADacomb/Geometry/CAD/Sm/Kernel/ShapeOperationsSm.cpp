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
