#include "KernelSm.h"

#include "CompSolidSm.h"
#include "CompoundSm.h"
#include "SmPyError.h"
#include "SolidSm.h"
#include "StepReaderSm.h"
#include "StepWriterSm.h"
#include "ext_shared.h"
#include "tessellate.h"
#include <SmApiBrep.h>
#include <SmApiCurves.h>
#include <SmApiGeneral.h>
#include <SmApiPrimitives.h>
#include <SmApiQueries.h>
#include <SmApiSurfaces.h>
#include <SmApiTrimmedSurfaces.h>
#include <SmCone.h>
#include <SmCylinder.h>
#include <SmLine.h>
#include <SmPoly.h>
#include <SmSphere.h>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace CADacomb::CAD
{
    KernelSm::KernelSm()
    {
        install_sm_error_callback();
    }

    KernelSm::~KernelSm() {}

    std::unique_ptr<Solid> KernelSm::createBox(const glm::dvec3& minCorner, const glm::dvec3& dimensions) const
    {
        SmBrep*  boxBrep = nullptr;
        SmStatus status  = SmApiCreateBox(SmVector3d(minCorner.x, minCorner.y, minCorner.z), dimensions.x, dimensions.y, dimensions.z, boxBrep);
        if (status != SM_SUCCESS)
        {
            SmPyRaise(status, "SmApiCreateBox", __FILE__, __LINE__);
        }
        return std::make_unique<SolidSm>(boxBrep);
    }

    std::unique_ptr<Solid> KernelSm::createCylinder(const glm::dvec3& baseCenter, double radius, double height) const
    {
        SmBrep*  cylinderBrep = nullptr;
        SmStatus status       = SmApiCreateCylinder(SmVector3d(baseCenter.x, baseCenter.y, baseCenter.z), radius, height, cylinderBrep);
        if (status != SM_SUCCESS)
        {
            SmPyRaise(status, "SmApiCreateCylinder", __FILE__, __LINE__);
        }
        return std::make_unique<SolidSm>(cylinderBrep);
    }

    std::unique_ptr<Shape> KernelSm::createPlanarFace(const glm::dvec3& planeOrigin, const glm::dvec3& planeNormal, const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        double normalLength = glm::length(planeNormal);
        if (normalLength < 1e-12)
        {
            throw std::runtime_error("KernelSm::createPlanarFace: zero-length plane normal");
        }
        glm::dvec3 unitNormal = planeNormal / normalLength;

        SmTArray<SmCurve*> planarCurves;
        for (size_t loopIndex = 0; loopIndex < loops.size(); loopIndex++)
        {
            const std::vector<glm::dvec3>& loop = loops[loopIndex];
            if (loop.size() < 3)
            {
                continue;
            }

            std::vector<glm::dvec3> projectedLoop;
            projectedLoop.reserve(loop.size());
            for (size_t pointIndex = 0; pointIndex < loop.size(); pointIndex++)
            {
                const glm::dvec3& point = loop[pointIndex];
                double            dist  = glm::dot(point - planeOrigin, unitNormal);
                projectedLoop.push_back(point - dist * unitNormal);
            }

            for (size_t pointIndex = 0; pointIndex < projectedLoop.size(); pointIndex++)
            {
                const glm::dvec3& startPt = projectedLoop[pointIndex];
                const glm::dvec3& endPt   = projectedLoop[(pointIndex + 1) % projectedLoop.size()];
                if (glm::length(endPt - startPt) < 1e-10)
                {
                    continue;
                }

                SmLine*  line   = nullptr;
                SmStatus status = SmApiCreateLineSegment(SmPoint3d(startPt.x, startPt.y, startPt.z), SmPoint3d(endPt.x, endPt.y, endPt.z), line);
                if (status != SM_SUCCESS || line == nullptr)
                {
                    for (ULONG cleanupIndex = 0; cleanupIndex < planarCurves.GetSize(); cleanupIndex++)
                    {
                        delete planarCurves[cleanupIndex];
                    }
                    SmPyRaise(status, "SmApiCreateLineSegment", __FILE__, __LINE__);
                }
                planarCurves.Add(line);
            }
        }

        if (planarCurves.GetSize() < 3)
        {
            for (ULONG cleanupIndex = 0; cleanupIndex < planarCurves.GetSize(); cleanupIndex++)
            {
                delete planarCurves[cleanupIndex];
            }
            throw std::runtime_error("KernelSm::createPlanarFace: insufficient boundary segments");
        }

        SmBrep*  faceBrep = nullptr;
        SmStatus status   = SmApiCreatePlanarFaces(planarCurves, faceBrep);
        if (status != SM_SUCCESS || faceBrep == nullptr)
        {
            for (ULONG cleanupIndex = 0; cleanupIndex < planarCurves.GetSize(); cleanupIndex++)
            {
                delete planarCurves[cleanupIndex];
            }
            SmPyRaise(status, "SmApiCreatePlanarFaces", __FILE__, __LINE__);
        }

        return std::make_unique<SolidSm>(faceBrep);
    }

    std::unique_ptr<Shape> KernelSm::createFaceFromUVCurves(SmSurface* surface, const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        if (surface == nullptr)
        {
            throw std::runtime_error("KernelSm::createFaceFromUVCurves: null surface");
        }

        SmContext* ctx      = SmApiGetOrCreateContext();
        SmExtent2d uvDomain = surface->GetNaturalUVDomain();
        double     uSpan    = uvDomain.GetUMax() - uvDomain.GetUMin();

        SmTArray<ULONG>           curveLoops;
        SmTArray<SmBSplineCurve*> uvCurves;
        SmTArray<SmOrientType>    orientations;

        auto cleanup = [&]()
        {
            for (ULONG i = 0; i < uvCurves.GetSize(); i++)
            {
                delete uvCurves[i];
            }
        };

        for (size_t loopIndex = 0; loopIndex < loops.size(); loopIndex++)
        {
            const std::vector<glm::dvec3>& loop = loops[loopIndex];
            if (loop.size() < 3)
            {
                continue;
            }

            std::vector<SmPoint2d> uvPoints;
            uvPoints.reserve(loop.size());

            for (size_t pointIndex = 0; pointIndex < loop.size(); pointIndex++)
            {
                const glm::dvec3& pt       = loop[pointIndex];
                SmBoolean         bSuccess = FALSE;
                SmPoint2d         uvResult(0.0, 0.0);
                double            gap           = 0.0;
                SmBoolean         isMultivalued = FALSE;
                const SmPoint2d*  guessPtr      = uvPoints.empty() ? nullptr : &uvPoints.back();

                surface->DropPoint(SmPoint3d(pt.x, pt.y, pt.z), uvDomain, guessPtr, bSuccess, uvResult, gap, isMultivalued, SM_SO_MINIMIZE);
                if (!bSuccess && guessPtr != nullptr)
                {
                    surface->DropPoint(SmPoint3d(pt.x, pt.y, pt.z), uvDomain, nullptr, bSuccess, uvResult, gap, isMultivalued, SM_SO_MINIMIZE);
                }
                if (!bSuccess)
                {
                    cleanup();
                    throw std::runtime_error("KernelSm::createFaceFromUVCurves: DropPoint failed");
                }
                uvPoints.push_back(uvResult);
            }

            ULONG loopCurveCount = 0;
            for (size_t pointIndex = 0; pointIndex < uvPoints.size(); pointIndex++)
            {
                const SmPoint2d& uv0 = uvPoints[pointIndex];
                const SmPoint2d& uv1 = uvPoints[(pointIndex + 1) % uvPoints.size()];

                if (surface->IsPeriodic(uvDomain, SM_SP_U) && uSpan > 1e-10 && std::abs(uv1.x - uv0.x) > 0.5 * uSpan)
                {
                    cleanup();
                    throw std::runtime_error("KernelSm::createFaceFromUVCurves: loop crosses periodic U seam");
                }

                if (std::hypot(uv1.x - uv0.x, uv1.y - uv0.y) < 1e-10)
                {
                    continue;
                }

                SmBSplineCurve* uvCurve   = nullptr;
                SmStatus        segStatus = SmBSplineCurve::CreateLineSegment(*ctx, 2, SmPoint3d(uv0.x, uv0.y, 0.0), SmPoint3d(uv1.x, uv1.y, 0.0), uvCurve);
                if (segStatus != SM_SUCCESS || uvCurve == nullptr)
                {
                    cleanup();
                    SmPyRaise(segStatus, "SmBSplineCurve::CreateLineSegment", __FILE__, __LINE__);
                }

                uvCurves.Add(uvCurve);
                orientations.Add(SM_OT_SAME);
                loopCurveCount++;
            }

            if (loopCurveCount >= 3)
            {
                curveLoops.Add(loopCurveCount);
            }
            else
            {
                for (ULONG k = 0; k < loopCurveCount; k++)
                {
                    ULONG lastIdx = uvCurves.GetSize() - 1;
                    delete uvCurves[lastIdx];
                    uvCurves.RemoveAt(lastIdx);
                    orientations.RemoveAt(lastIdx);
                }
            }
        }

        if (curveLoops.GetSize() == 0 || uvCurves.GetSize() < 3)
        {
            cleanup();
            throw std::runtime_error("KernelSm::createFaceFromUVCurves: insufficient boundary segments");
        }

        SmBrep*             faceBrep = new (*ctx) SmBrep();
        SmTArray<SmPoint3d> emptyLoopPoints;
        SmRegion*           newRegion    = nullptr;
        SmShell*            newShell     = nullptr;
        SmFace*             newFace      = nullptr;
        SmBoolean           useCrvOnSurf = TRUE;

        SmStatus status =
          faceBrep->MakeFaceWithCurves(nullptr, curveLoops, nullptr, &uvCurves, orientations, emptyLoopPoints, surface, uvDomain, SM_OT_SAME, newRegion, newShell, newFace, &useCrvOnSurf);
        if (status != SM_SUCCESS || newFace == nullptr)
        {
            delete faceBrep;
            SmPyRaise(status, "SmBrep::MakeFaceWithCurves", __FILE__, __LINE__);
        }

        return std::make_unique<SolidSm>(faceBrep);
    }

    std::unique_ptr<Shape> KernelSm::createBSplineFace(size_t numRows, size_t numCols, const std::vector<glm::dvec3>& controlPoints, const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        if (numRows < 4 || numCols < 4 || controlPoints.size() != numRows * numCols)
        {
            throw std::runtime_error("KernelSm::createBSplineFace: invalid control point grid");
        }

        SmTArray<SmPoint3d> smControlPoints;
        smControlPoints.SetSize(static_cast<ULONG>(controlPoints.size()));
        for (size_t i = 0; i < controlPoints.size(); i++)
        {
            smControlPoints[static_cast<ULONG>(i)] = SmPoint3d(controlPoints[i].x, controlPoints[i].y, controlPoints[i].z);
        }

        SmSurface* surface = nullptr;
        SmStatus   status  = SmApiCreateSurface(smControlPoints, static_cast<ULONG>(numRows), static_cast<ULONG>(numCols), surface);
        if (status != SM_SUCCESS || surface == nullptr)
        {
            SmPyRaise(status, "SmApiCreateSurface", __FILE__, __LINE__);
        }

        try
        {
            return createFaceFromUVCurves(surface, loops);
        }
        catch (const std::exception&)
        {
            delete surface;
            throw;
        }
    }

    std::unique_ptr<Shape> KernelSm::trimSurfaceWith3dCurves(SmSurface* surface, const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        SmTArray<ULONG>    curveLoops;
        SmTArray<SmCurve*> curves3d;
        for (size_t loopIndex = 0; loopIndex < loops.size(); loopIndex++)
        {
            const std::vector<glm::dvec3>& loop = loops[loopIndex];
            if (loop.size() < 3)
            {
                continue;
            }

            ULONG loopCurveCount = 0;
            for (size_t pointIndex = 0; pointIndex < loop.size(); pointIndex++)
            {
                const glm::dvec3& startPt = loop[pointIndex];
                const glm::dvec3& endPt   = loop[(pointIndex + 1) % loop.size()];
                if (glm::length(endPt - startPt) < 1e-10)
                {
                    continue;
                }

                SmLine*  line       = nullptr;
                SmStatus lineStatus = SmApiCreateLineSegment(SmPoint3d(startPt.x, startPt.y, startPt.z), SmPoint3d(endPt.x, endPt.y, endPt.z), line);
                if (lineStatus != SM_SUCCESS || line == nullptr)
                {
                    delete surface;
                    for (ULONG cleanupIndex = 0; cleanupIndex < curves3d.GetSize(); cleanupIndex++)
                    {
                        delete curves3d[cleanupIndex];
                    }
                    SmPyRaise(lineStatus, "SmApiCreateLineSegment", __FILE__, __LINE__);
                }
                curves3d.Add(line);
                loopCurveCount++;
            }

            if (loopCurveCount >= 3)
            {
                curveLoops.Add(loopCurveCount);
            }
            else
            {
                for (ULONG k = 0; k < loopCurveCount; k++)
                {
                    ULONG lastIdx = curves3d.GetSize() - 1;
                    delete curves3d[lastIdx];
                    curves3d.RemoveAt(lastIdx);
                }
            }
        }

        if (curveLoops.GetSize() == 0 || curves3d.GetSize() < 3)
        {
            delete surface;
            for (ULONG cleanupIndex = 0; cleanupIndex < curves3d.GetSize(); cleanupIndex++)
            {
                delete curves3d[cleanupIndex];
            }
            throw std::runtime_error("KernelSm::trimSurfaceWith3dCurves: insufficient boundary segments");
        }

        SmBrep*  faceBrep = nullptr;
        SmStatus status   = SmApiTrimSurfaceWith3dCurves(surface, curveLoops, curves3d, faceBrep);
        if (status != SM_SUCCESS || faceBrep == nullptr)
        {
            SmPyRaise(status, "SmApiTrimSurfaceWith3dCurves", __FILE__, __LINE__);
        }

        return std::make_unique<SolidSm>(faceBrep);
    }

    std::unique_ptr<Shape> KernelSm::createCylindricalFace(const glm::dvec3& origin, const glm::dvec3& axis, double radius, double height, const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        double axisLen = glm::length(axis);
        if (axisLen < 1e-12 || radius <= 1e-10 || height <= 1e-10)
        {
            throw std::runtime_error("KernelSm::createCylindricalFace: invalid cylinder parameters");
        }

        glm::dvec3 unitAxis = axis / axisLen;
        glm::dvec3 fallback = (std::abs(unitAxis.x) < 0.9) ? glm::dvec3(1.0, 0.0, 0.0) : glm::dvec3(0.0, 1.0, 0.0);
        glm::dvec3 xAxis    = glm::normalize(glm::cross(unitAxis, fallback));
        glm::dvec3 yAxis    = glm::normalize(glm::cross(unitAxis, xAxis));

        // Extend cylinder slightly beyond loop bounds along axis so 3D/UV boundary curves sit cleanly on the surface.
        double     pad        = std::max(height * 0.05, 1e-3);
        glm::dvec3 paddedOrig = origin - pad * unitAxis;
        double     paddedH    = height + 2.0 * pad;

        SmContext* ctx = SmApiGetOrCreateContext();

        try
        {
            SmCylinder* uvCylinder = new (ctx) SmCylinder(
              SmPoint3d(paddedOrig.x, paddedOrig.y, paddedOrig.z), SmVector3d(xAxis.x, xAxis.y, xAxis.z), SmVector3d(yAxis.x, yAxis.y, yAxis.z), radius, 0.0, 360.0, paddedH, FALSE, FALSE, FALSE, ctx);
            return createFaceFromUVCurves(uvCylinder, loops);
        }
        catch (const std::exception&)
        {
        }

        SmCylinder* cylinder = new (ctx) SmCylinder(
          SmPoint3d(paddedOrig.x, paddedOrig.y, paddedOrig.z), SmVector3d(xAxis.x, xAxis.y, xAxis.z), SmVector3d(yAxis.x, yAxis.y, yAxis.z), radius, 0.0, 360.0, paddedH, FALSE, FALSE, FALSE, ctx);
        return trimSurfaceWith3dCurves(cylinder, loops);
    }

    std::unique_ptr<Shape> KernelSm::createConicalFace(const glm::dvec3&                           origin,
                                                       const glm::dvec3&                           axis,
                                                       double                                      botRadius,
                                                       double                                      topRadius,
                                                       double                                      height,
                                                       const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        double axisLen = glm::length(axis);
        if (axisLen < 1e-12 || height <= 1e-10 || (botRadius <= 1e-10 && topRadius <= 1e-10))
        {
            throw std::runtime_error("KernelSm::createConicalFace: invalid cone parameters");
        }

        glm::dvec3 unitAxis = axis / axisLen;
        glm::dvec3 fallback = (std::abs(unitAxis.x) < 0.9) ? glm::dvec3(1.0, 0.0, 0.0) : glm::dvec3(0.0, 1.0, 0.0);
        glm::dvec3 xAxis    = glm::normalize(glm::cross(unitAxis, fallback));
        glm::dvec3 yAxis    = glm::normalize(glm::cross(unitAxis, xAxis));

        double     pad        = std::max(height * 0.05, 1e-3);
        double     slope      = (topRadius - botRadius) / height;
        glm::dvec3 paddedOrig = origin - pad * unitAxis;
        double     paddedBotR = std::max(botRadius - slope * pad, 0.0);
        double     paddedTopR = std::max(topRadius + slope * pad, 0.0);
        double     paddedH    = height + 2.0 * pad;

        SmContext*       ctx = SmApiGetOrCreateContext();
        SmAxis2Placement placement(SmPoint3d(paddedOrig.x, paddedOrig.y, paddedOrig.z), SmVector3d(xAxis.x, xAxis.y, xAxis.z), SmVector3d(yAxis.x, yAxis.y, yAxis.z));

        SmCone*  cone   = nullptr;
        SmStatus status = SmCone::CreateCanonical(*ctx, placement, paddedBotR, paddedTopR, paddedH, cone);
        if (status != SM_SUCCESS || cone == nullptr)
        {
            SmPyRaise(status, "SmCone::CreateCanonical", __FILE__, __LINE__);
        }

        try
        {
            return createFaceFromUVCurves(cone, loops);
        }
        catch (const std::exception&)
        {
        }

        SmCone*  fallbackCone = nullptr;
        SmStatus fbStatus     = SmCone::CreateCanonical(*ctx, placement, paddedBotR, paddedTopR, paddedH, fallbackCone);
        if (fbStatus != SM_SUCCESS || fallbackCone == nullptr)
        {
            SmPyRaise(fbStatus, "SmCone::CreateCanonical", __FILE__, __LINE__);
        }
        return trimSurfaceWith3dCurves(fallbackCone, loops);
    }

    std::unique_ptr<Shape> KernelSm::createSphericalFace(const glm::dvec3& center, double radius, const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        if (radius <= 1e-10)
        {
            throw std::runtime_error("KernelSm::createSphericalFace: invalid sphere radius");
        }

        SmContext*       ctx = SmApiGetOrCreateContext();
        SmAxis2Placement placement(SmPoint3d(center.x, center.y, center.z), SmVector3d(1.0, 0.0, 0.0), SmVector3d(0.0, 1.0, 0.0));

        SmSphere* sphere = nullptr;
        SmStatus  status = SmSphere::CreateCanonical(*ctx, placement, radius, sphere);
        if (status != SM_SUCCESS || sphere == nullptr)
        {
            SmPyRaise(status, "SmSphere::CreateCanonical", __FILE__, __LINE__);
        }

        try
        {
            return createFaceFromUVCurves(sphere, loops);
        }
        catch (const std::exception&)
        {
        }

        SmSphere* fallbackSphere = nullptr;
        SmStatus  fbStatus       = SmSphere::CreateCanonical(*ctx, placement, radius, fallbackSphere);
        if (fbStatus != SM_SUCCESS || fallbackSphere == nullptr)
        {
            SmPyRaise(fbStatus, "SmSphere::CreateCanonical", __FILE__, __LINE__);
        }
        return trimSurfaceWith3dCurves(fallbackSphere, loops);
    }

    std::unique_ptr<Shape> KernelSm::mergeShapes(const std::vector<const Shape*>& shapes) const
    {
        if (shapes.empty())
        {
            throw std::runtime_error("KernelSm::mergeShapes: no shapes provided");
        }

        SmBrep* assembledBrep = copyBrepFromShape(*shapes[0]);
        for (size_t shapeIndex = 1; shapeIndex < shapes.size(); shapeIndex++)
        {
            const SolidSm& solid   = dynamic_cast<const SolidSm&>(*shapes[shapeIndex]);
            const SmBrep*  srcBrep = solid.getBrep();
            if (srcBrep == nullptr)
            {
                smlibpy::delete_brep(assembledBrep);
                throw std::runtime_error("KernelSm::mergeShapes: null BRep in shape");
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

    std::unique_ptr<Shape> KernelSm::stitch(const Shape& shape, double tolerance, bool tryMakeSolid) const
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

    void KernelSm::unifyNormals(Shape& shape) const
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

    std::unique_ptr<Shape> KernelSm::booleanUnion(const Shape& shapeA, const Shape& shapeB) const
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

    std::unique_ptr<Shape> KernelSm::booleanDifference(const Shape& shapeA, const Shape& shapeB) const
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

    std::unique_ptr<Shape> KernelSm::booleanIntersection(const Shape& shapeA, const Shape& shapeB) const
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

    std::unique_ptr<Shape> KernelSm::extrudeFaces(const Shape& shape, const std::vector<size_t>& faceIndices, double distance) const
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
                throw std::runtime_error("KernelSm::extrudeFaces: failed to copy face");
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

    std::unique_ptr<Triangulation> KernelSm::tessellate(const Shape& shape, const TessellationOptions& options) const
    {
        std::vector<size_t> unusedFaceIndices;
        return tessellateWithFaceIndices(shape, options, unusedFaceIndices);
    }

    std::unique_ptr<Triangulation> KernelSm::tessellateWithFaceIndices(const Shape& shape, const TessellationOptions& options, std::vector<size_t>& outTriangleFaceIndices) const
    {
        outTriangleFaceIndices.clear();

        const SolidSm&             solid = dynamic_cast<const SolidSm&>(shape);
        smlibpy::TessellateOptions smOptions;
        smOptions.chord_height_tolerance      = options.getChordHeightTolerance();
        smOptions.surface_angle_tolerance_deg = options.getSurfaceAngleToleranceDeg();

        smlibpy::Tessellation tessellation = smlibpy::tessellate(solid.getBrep(), smOptions);
        if (tessellation.status != SM_SUCCESS)
        {
            SmPyRaise(tessellation.status, "smlibpy::tessellate", __FILE__, __LINE__);
        }

        std::vector<int32_t> polyFaceIds = smlibpy::poly_face_indices(tessellation.mesh, solid.getBrep());

        std::unique_ptr<Triangulation> result = std::make_unique<Triangulation>();

        SmTArray<SmPolyVertex*> polyVertices;
        SmTArray<SmPolyFace*>   polyFaces;
        tessellation.mesh->GetPolyVertices(polyVertices);
        tessellation.mesh->GetPolyFaces(polyFaces);

        std::unordered_map<SmPolyVertex*, size_t> vertexIndexMap;
        vertexIndexMap.reserve(polyVertices.GetSize());
        result->vertices.reserve(polyVertices.GetSize());

        for (ULONG vertexIndex = 0; vertexIndex < polyVertices.GetSize(); vertexIndex++)
        {
            SmPolyVertex*    polyVertex = polyVertices[vertexIndex];
            const SmPoint3d& point      = polyVertex->GetPoint();
            vertexIndexMap[polyVertex]  = vertexIndex;
            result->vertices.push_back(glm::dvec3(point.x, point.y, point.z));
        }

        size_t validPolyIndex = 0;
        for (ULONG faceIndex = 0; faceIndex < polyFaces.GetSize(); faceIndex++)
        {
            SmPolyLoop* outerLoop = polyFaces[faceIndex]->GetOuterPolyLoop();
            if (outerLoop == nullptr)
            {
                continue;
            }
            SmTArray<SmPolyEdge*> loopEdges;
            outerLoop->GetPolyEdges(loopEdges);
            if (loopEdges.GetSize() < 3)
            {
                continue;
            }

            size_t brepFaceId = 0;
            if (validPolyIndex < polyFaceIds.size() && polyFaceIds[validPolyIndex] >= 0)
            {
                brepFaceId = static_cast<size_t>(polyFaceIds[validPolyIndex]);
            }
            validPolyIndex++;

            size_t firstVertexIndex = vertexIndexMap[loopEdges[0]->GetStartPolyVertex()];
            for (ULONG edgeIndex = 1; edgeIndex + 1 < loopEdges.GetSize(); edgeIndex++)
            {
                size_t secondVertexIndex = vertexIndexMap[loopEdges[edgeIndex]->GetStartPolyVertex()];
                size_t thirdVertexIndex  = vertexIndexMap[loopEdges[edgeIndex + 1]->GetStartPolyVertex()];
                result->indices.push_back(firstVertexIndex);
                result->indices.push_back(secondVertexIndex);
                result->indices.push_back(thirdVertexIndex);
                outTriangleFaceIndices.push_back(brepFaceId);
            }
        }

        smlibpy::delete_polybrep(tessellation.mesh);
        return result;
    }

    std::vector<std::unique_ptr<Shape>> KernelSm::loadStepFile(const std::string& filePath) const
    {
        StepReaderSm reader;
        return reader.loadFile(filePath);
    }

    std::vector<std::unique_ptr<Shape>> KernelSm::loadStepStream(std::istream& inputStream) const
    {
        StepReaderSm reader;
        return reader.loadStream(inputStream);
    }

    void KernelSm::saveStepFile(const Shape& shape, const std::string& filePath, const std::string& productName, const glm::dmat4& transformation) const
    {
        StepWriterSm writer;
        writer.writeShape(shape, filePath, productName, transformation);
    }

    void KernelSm::saveStepStream(const Shape& shape, std::ostream& outputStream, const std::string& productName, const glm::dmat4& transformation) const
    {
        StepWriterSm writer;
        writer.writeShape(shape, outputStream, productName, transformation);
    }

    SmBrep* KernelSm::copyBrepFromShape(const Shape& shape) const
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
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <sstream>

TEST_CASE("KernelSm/CreateBoxWithHoleAndTessellate")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> box      = kernel.createBox(glm::dvec3(-30.0, -20.0, -10.0), glm::dvec3(60.0, 40.0, 20.0));
    std::unique_ptr<CADacomb::CAD::Solid> cylinder = kernel.createCylinder(glm::dvec3(0.0, 0.0, -15.0), 10.0, 30.0);
    std::unique_ptr<CADacomb::CAD::Shape> result   = kernel.booleanDifference(*box, *cylinder);

    REQUIRE(result != nullptr);
    REQUIRE(result->getShapeType() == CADacomb::CAD::ShapeType::Solid);

    const CADacomb::CAD::Solid& resultSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*result);
    REQUIRE(resultSolid.isManifold());

    CADacomb::AABB3 bounds = resultSolid.getAABB();
    REQUIRE(bounds.getMin().x == Catch::Approx(-30.0));
    REQUIRE(bounds.getMin().y == Catch::Approx(-20.0));
    REQUIRE(bounds.getMin().z == Catch::Approx(-10.0));
    REQUIRE(bounds.getMax().x == Catch::Approx(30.0));
    REQUIRE(bounds.getMax().y == Catch::Approx(20.0));
    REQUIRE(bounds.getMax().z == Catch::Approx(10.0));

    double expectedVolume = (60.0 * 40.0 * 20.0) - (3.14159265358979323846 * 10.0 * 10.0 * 20.0);
    REQUIRE(resultSolid.getVolume() == Catch::Approx(expectedVolume).epsilon(1e-3));
    REQUIRE(resultSolid.getSurfaceArea() > 0.0);

    CADacomb::CAD::TessellationOptions options;
    options.setChordHeightTolerance(0.05);
    options.setSurfaceAngleToleranceDeg(15.0);

    std::unique_ptr<CADacomb::Triangulation> mesh = kernel.tessellate(*result, options);
    REQUIRE(mesh != nullptr);
    REQUIRE(!mesh->vertices.empty());
    REQUIRE(!mesh->indices.empty());
    REQUIRE(mesh->indices.size() % 3 == 0);
}

TEST_CASE("KernelSm/SubshapeHierarchyTraversal")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> box      = kernel.createBox(glm::dvec3(-30.0, -20.0, -10.0), glm::dvec3(60.0, 40.0, 20.0));
    std::unique_ptr<CADacomb::CAD::Solid> cylinder = kernel.createCylinder(glm::dvec3(0.0, 0.0, -15.0), 10.0, 30.0);
    std::unique_ptr<CADacomb::CAD::Shape> result   = kernel.booleanDifference(*box, *cylinder);

    const CADacomb::CAD::Solid&                        resultSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*result);
    std::vector<std::unique_ptr<CADacomb::CAD::Shell>> shells      = resultSolid.getShells();
    REQUIRE(shells.size() == 1);
    REQUIRE(shells[0]->getShapeType() == CADacomb::CAD::ShapeType::Shell);
    REQUIRE(shells[0]->isClosed());

    std::vector<std::unique_ptr<CADacomb::CAD::Face>> faces = shells[0]->getFaces();
    REQUIRE(faces.size() >= 7);

    double totalFaceArea  = 0.0;
    size_t planeCount     = 0;
    size_t cylinderCount  = 0;
    size_t innerWireCount = 0;

    for (size_t faceIndex = 0; faceIndex < faces.size(); faceIndex++)
    {
        const CADacomb::CAD::Face& face = *faces[faceIndex];
        REQUIRE(face.getShapeType() == CADacomb::CAD::ShapeType::Face);
        totalFaceArea += face.getSurfaceArea();

        if (face.getSurfaceType() == CADacomb::CAD::SurfaceType::Plane)
        {
            planeCount++;
        }
        else if (face.getSurfaceType() == CADacomb::CAD::SurfaceType::Cylinder)
        {
            cylinderCount++;
        }

        std::vector<std::unique_ptr<CADacomb::CAD::Wire>> wires = face.getWires();
        REQUIRE(!wires.empty());
        REQUIRE(wires[0]->getShapeType() == CADacomb::CAD::ShapeType::Wire);
        REQUIRE(wires[0]->isOuterWire());
        REQUIRE(wires[0]->isClosed());

        for (size_t wireIndex = 0; wireIndex < wires.size(); wireIndex++)
        {
            if (!wires[wireIndex]->isOuterWire())
            {
                innerWireCount++;
            }

            std::vector<std::unique_ptr<CADacomb::CAD::Edge>> edges = wires[wireIndex]->getEdges();
            REQUIRE(!edges.empty());

            for (size_t edgeIndex = 0; edgeIndex < edges.size(); edgeIndex++)
            {
                const CADacomb::CAD::Edge& edge = *edges[edgeIndex];
                REQUIRE(edge.getShapeType() == CADacomb::CAD::ShapeType::Edge);
                REQUIRE((edge.getCurveType() == CADacomb::CAD::CurveType::Line || edge.getCurveType() == CADacomb::CAD::CurveType::Circle));

                std::unique_ptr<CADacomb::CAD::Vertex> startVertex = edge.getStart();
                std::unique_ptr<CADacomb::CAD::Vertex> endVertex   = edge.getEnd();
                REQUIRE(startVertex != nullptr);
                REQUIRE(endVertex != nullptr);
                REQUIRE(startVertex->getShapeType() == CADacomb::CAD::ShapeType::Vertex);
                REQUIRE(endVertex->getShapeType() == CADacomb::CAD::ShapeType::Vertex);
            }
        }
    }

    REQUIRE(planeCount == 6);
    REQUIRE(cylinderCount >= 1);
    REQUIRE(innerWireCount == 2);
    REQUIRE(totalFaceArea == Catch::Approx(resultSolid.getSurfaceArea()).epsilon(1e-3));
}

TEST_CASE("KernelSm/StepExportAndImportRoundTrip")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> box      = kernel.createBox(glm::dvec3(-30.0, -20.0, -10.0), glm::dvec3(60.0, 40.0, 20.0));
    std::unique_ptr<CADacomb::CAD::Solid> cylinder = kernel.createCylinder(glm::dvec3(0.0, 0.0, -15.0), 10.0, 30.0);
    std::unique_ptr<CADacomb::CAD::Shape> original = kernel.booleanDifference(*box, *cylinder);

    const CADacomb::CAD::Solid& originalSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*original);
    double                      originalVol   = originalSolid.getVolume();
    double                      originalArea  = originalSolid.getSurfaceArea();

    std::string tempStepPath = (std::filesystem::temp_directory_path() / "cadacomb_roundtrip_test.step").string();
    kernel.saveStepFile(*original, tempStepPath, "BoxWithHole");

    std::vector<std::unique_ptr<CADacomb::CAD::Shape>> loadedShapes = kernel.loadStepFile(tempStepPath);
    std::filesystem::remove(tempStepPath);

    REQUIRE(loadedShapes.size() == 1);
    REQUIRE(loadedShapes[0] != nullptr);
    REQUIRE(loadedShapes[0]->getShapeType() == CADacomb::CAD::ShapeType::Solid);

    const CADacomb::CAD::Solid& loadedSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*loadedShapes[0]);
    REQUIRE(loadedSolid.getName() == "BoxWithHole");
    REQUIRE(loadedSolid.isManifold());
    REQUIRE(loadedSolid.getVolume() == Catch::Approx(originalVol).epsilon(1e-3));
    REQUIRE(loadedSolid.getSurfaceArea() == Catch::Approx(originalArea).epsilon(1e-3));

    CADacomb::AABB3 bounds = loadedSolid.getAABB();
    REQUIRE(bounds.getMin().x == Catch::Approx(-30.0).margin(1e-3));
    REQUIRE(bounds.getMin().y == Catch::Approx(-20.0).margin(1e-3));
    REQUIRE(bounds.getMin().z == Catch::Approx(-10.0).margin(1e-3));
    REQUIRE(bounds.getMax().x == Catch::Approx(30.0).margin(1e-3));
    REQUIRE(bounds.getMax().y == Catch::Approx(20.0).margin(1e-3));
    REQUIRE(bounds.getMax().z == Catch::Approx(10.0).margin(1e-3));

    CADacomb::CAD::TessellationOptions options;
    options.setChordHeightTolerance(0.05);
    options.setSurfaceAngleToleranceDeg(15.0);

    std::unique_ptr<CADacomb::Triangulation> mesh = kernel.tessellate(*loadedShapes[0], options);
    REQUIRE(mesh != nullptr);
    REQUIRE(!mesh->vertices.empty());
    REQUIRE(!mesh->indices.empty());
}

TEST_CASE("KernelSm/ShapeTransformations")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> box = kernel.createBox(glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(10.0, 20.0, 30.0));
    REQUIRE(box != nullptr);

    glm::dvec3 initialCenter = box->getCenterOfMass();
    REQUIRE(initialCenter.x == Catch::Approx(5.0).margin(1e-3));
    REQUIRE(initialCenter.y == Catch::Approx(10.0).margin(1e-3));
    REQUIRE(initialCenter.z == Catch::Approx(15.0).margin(1e-3));

    box->translate(glm::dvec3(10.0, 20.0, 30.0));
    glm::dvec3 translatedCenter = box->getCenterOfMass();
    REQUIRE(translatedCenter.x == Catch::Approx(15.0).margin(1e-3));
    REQUIRE(translatedCenter.y == Catch::Approx(30.0).margin(1e-3));
    REQUIRE(translatedCenter.z == Catch::Approx(45.0).margin(1e-3));

    CADacomb::AABB3 translatedBounds = box->getAABB();
    REQUIRE(translatedBounds.getMin().x == Catch::Approx(10.0).margin(1e-3));
    REQUIRE(translatedBounds.getMin().y == Catch::Approx(20.0).margin(1e-3));
    REQUIRE(translatedBounds.getMin().z == Catch::Approx(30.0).margin(1e-3));
    REQUIRE(translatedBounds.getMax().x == Catch::Approx(20.0).margin(1e-3));
    REQUIRE(translatedBounds.getMax().y == Catch::Approx(40.0).margin(1e-3));
    REQUIRE(translatedBounds.getMax().z == Catch::Approx(60.0).margin(1e-3));

    double originalVolume = box->getVolume();
    box->scale(translatedCenter, 2.0);
    REQUIRE(box->getVolume() == Catch::Approx(originalVolume * 8.0).epsilon(1e-3));

    glm::dvec3 scaledCenter = box->getCenterOfMass();
    REQUIRE(scaledCenter.x == Catch::Approx(15.0).margin(1e-3));
    REQUIRE(scaledCenter.y == Catch::Approx(30.0).margin(1e-3));
    REQUIRE(scaledCenter.z == Catch::Approx(45.0).margin(1e-3));

    box->rotate(scaledCenter, glm::dvec3(0.0, 0.0, 1.0), glm::radians(90.0));
    glm::dvec3 rotatedCenter = box->getCenterOfMass();
    REQUIRE(rotatedCenter.x == Catch::Approx(15.0).margin(1e-3));
    REQUIRE(rotatedCenter.y == Catch::Approx(30.0).margin(1e-3));
    REQUIRE(rotatedCenter.z == Catch::Approx(45.0).margin(1e-3));
}

TEST_CASE("KernelSm/GeometricEvaluations")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> cylinder = kernel.createCylinder(glm::dvec3(0.0, 0.0, 0.0), 5.0, 20.0);
    REQUIRE(cylinder != nullptr);

    std::vector<std::unique_ptr<CADacomb::CAD::Shell>> shells = cylinder->getShells();
    REQUIRE(!shells.empty());

    std::vector<std::unique_ptr<CADacomb::CAD::Face>> faces = shells[0]->getFaces();
    REQUIRE(!faces.empty());

    for (size_t faceIndex = 0; faceIndex < faces.size(); faceIndex++)
    {
        const CADacomb::CAD::Face&        face     = *faces[faceIndex];
        std::pair<glm::dvec2, glm::dvec2> uvBounds = face.getUVBounds();
        REQUIRE(uvBounds.first.x <= uvBounds.second.x);
        REQUIRE(uvBounds.first.y <= uvBounds.second.y);

        double midU = 0.5 * (uvBounds.first.x + uvBounds.second.x);
        double midV = 0.5 * (uvBounds.first.y + uvBounds.second.y);

        glm::dvec3      surfacePoint = face.evaluatePoint(midU, midV);
        CADacomb::AABB3 solidBounds  = cylinder->getAABB();
        REQUIRE(solidBounds.contains(surfacePoint));

        glm::dvec3 normal = face.evaluateNormal(midU, midV);
        REQUIRE(glm::length(normal) == Catch::Approx(1.0).margin(1e-3));

        std::pair<glm::dvec3, glm::dvec3> tangents = face.evaluateTangents(midU, midV);
        REQUIRE(glm::length(tangents.first) > 0.0);
        REQUIRE(glm::length(tangents.second) > 0.0);

        std::vector<std::unique_ptr<CADacomb::CAD::Wire>> wires = face.getWires();
        for (size_t wireIndex = 0; wireIndex < wires.size(); wireIndex++)
        {
            std::vector<std::unique_ptr<CADacomb::CAD::Edge>> edges = wires[wireIndex]->getEdges();
            for (size_t edgeIndex = 0; edgeIndex < edges.size(); edgeIndex++)
            {
                const CADacomb::CAD::Edge& edge = *edges[edgeIndex];
                REQUIRE(edge.getLength() > 0.0);

                std::pair<double, double> range = edge.getParameterRange();
                REQUIRE(range.first < range.second);

                glm::dvec3 startPoint = edge.evaluatePoint(range.first);
                glm::dvec3 endPoint   = edge.evaluatePoint(range.second);
                REQUIRE(edge.getStart() != nullptr);
                REQUIRE(edge.getEnd() != nullptr);

                double     midParam = 0.5 * (range.first + range.second);
                glm::dvec3 tangent  = edge.evaluateTangent(midParam);
                REQUIRE(glm::length(tangent) == Catch::Approx(1.0).margin(1e-3));
            }
        }
    }
}

TEST_CASE("KernelSm/PlanarFaceMergeAndStitch")
{
    CADacomb::CAD::KernelSm kernel;

    std::vector<std::unique_ptr<CADacomb::CAD::Shape>> faces;
    faces.push_back(kernel.createPlanarFace(glm::dvec3(0.0, 0.0, 0.0),
                                            glm::dvec3(0.0, 0.0, -1.0),
                                            {
                                              { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.0, 1.0, 0.0), glm::dvec3(1.0, 1.0, 0.0), glm::dvec3(1.0, 0.0, 0.0) }
    }));
    faces.push_back(kernel.createPlanarFace(glm::dvec3(0.0, 0.0, 1.0),
                                            glm::dvec3(0.0, 0.0, 1.0),
                                            {
                                              { glm::dvec3(0.0, 0.0, 1.0), glm::dvec3(1.0, 0.0, 1.0), glm::dvec3(1.0, 1.0, 1.0), glm::dvec3(0.0, 1.0, 1.0) }
    }));
    faces.push_back(kernel.createPlanarFace(glm::dvec3(0.0, 0.0, 0.0),
                                            glm::dvec3(0.0, -1.0, 0.0),
                                            {
                                              { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(1.0, 0.0, 1.0), glm::dvec3(0.0, 0.0, 1.0) }
    }));
    faces.push_back(kernel.createPlanarFace(glm::dvec3(0.0, 1.0, 0.0),
                                            glm::dvec3(0.0, 1.0, 0.0),
                                            {
                                              { glm::dvec3(0.0, 1.0, 0.0), glm::dvec3(0.0, 1.0, 1.0), glm::dvec3(1.0, 1.0, 1.0), glm::dvec3(1.0, 1.0, 0.0) }
    }));
    faces.push_back(kernel.createPlanarFace(glm::dvec3(0.0, 0.0, 0.0),
                                            glm::dvec3(-1.0, 0.0, 0.0),
                                            {
                                              { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 1.0), glm::dvec3(0.0, 1.0, 1.0), glm::dvec3(0.0, 1.0, 0.0) }
    }));
    faces.push_back(kernel.createPlanarFace(glm::dvec3(1.0, 0.0, 0.0),
                                            glm::dvec3(1.0, 0.0, 0.0),
                                            {
                                              { glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(1.0, 1.0, 0.0), glm::dvec3(1.0, 1.0, 1.0), glm::dvec3(1.0, 0.0, 1.0) }
    }));

    std::vector<const CADacomb::CAD::Shape*> facePtrs;
    for (size_t faceIndex = 0; faceIndex < faces.size(); faceIndex++)
    {
        facePtrs.push_back(faces[faceIndex].get());
    }

    std::unique_ptr<CADacomb::CAD::Shape> merged   = kernel.mergeShapes(facePtrs);
    std::unique_ptr<CADacomb::CAD::Shape> stitched = kernel.stitch(*merged, 1e-4, true);
    kernel.unifyNormals(*stitched);

    CADacomb::CAD::TessellationOptions       tessOptions;
    std::unique_ptr<CADacomb::Triangulation> tri = kernel.tessellate(*stitched, tessOptions);
    REQUIRE(tri != nullptr);
    REQUIRE(tri->indices.size() >= 36);
}

TEST_CASE("KernelSm/StepStreamRoundTrip")
{
    CADacomb::CAD::KernelSm kernel;

    std::unique_ptr<CADacomb::CAD::Solid> box      = kernel.createBox(glm::dvec3(-30.0, -20.0, -10.0), glm::dvec3(60.0, 40.0, 20.0));
    std::unique_ptr<CADacomb::CAD::Solid> cylinder = kernel.createCylinder(glm::dvec3(0.0, 0.0, -15.0), 10.0, 30.0);
    std::unique_ptr<CADacomb::CAD::Shape> original = kernel.booleanDifference(*box, *cylinder);

    const CADacomb::CAD::Solid& originalSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*original);
    double                      originalVol   = originalSolid.getVolume();

    std::stringstream stepStream(std::ios::in | std::ios::out | std::ios::binary);
    kernel.saveStepStream(*original, stepStream, "StreamBoxWithHole");
    REQUIRE_FALSE(stepStream.str().empty());

    std::vector<std::unique_ptr<CADacomb::CAD::Shape>> loadedShapes = kernel.loadStepStream(stepStream);
    REQUIRE(loadedShapes.size() == 1);
    REQUIRE(loadedShapes[0] != nullptr);
    REQUIRE(loadedShapes[0]->getShapeType() == CADacomb::CAD::ShapeType::Solid);

    const CADacomb::CAD::Solid& loadedSolid = dynamic_cast<const CADacomb::CAD::Solid&>(*loadedShapes[0]);
    CHECK(loadedSolid.getName() == "StreamBoxWithHole");
    CHECK(loadedSolid.isManifold());
    CHECK(loadedSolid.getVolume() == Catch::Approx(originalVol).epsilon(1e-3));

    CADacomb::AABB3 bounds = loadedSolid.getAABB();
    CHECK(bounds.getMin().x == Catch::Approx(-30.0).margin(1e-3));
    CHECK(bounds.getMin().y == Catch::Approx(-20.0).margin(1e-3));
    CHECK(bounds.getMin().z == Catch::Approx(-10.0).margin(1e-3));
    CHECK(bounds.getMax().x == Catch::Approx(30.0).margin(1e-3));
    CHECK(bounds.getMax().y == Catch::Approx(20.0).margin(1e-3));
    CHECK(bounds.getMax().z == Catch::Approx(10.0).margin(1e-3));
}
#endif
