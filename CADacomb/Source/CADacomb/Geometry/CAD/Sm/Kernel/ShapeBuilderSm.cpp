#include "ShapeBuilderSm.h"

#include "CADacomb/Geometry/CAD/Sm/Topology/SolidSm.h"
#include "SmPyError.h"
#include "ext_shared.h"
#include <SmApiBrep.h>
#include <SmApiCurves.h>
#include <SmApiGeneral.h>
#include <SmApiPrimitives.h>
#include <SmApiSurfaces.h>
#include <SmApiTrimmedSurfaces.h>
#include <SmCone.h>
#include <SmCylinder.h>
#include <SmLine.h>
#include <SmSphere.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace CADacomb::CAD
{
    ShapeBuilderSm::ShapeBuilderSm() {}

    ShapeBuilderSm::~ShapeBuilderSm() {}

    std::unique_ptr<Solid> ShapeBuilderSm::createBox(const glm::dvec3& minCorner, const glm::dvec3& dimensions) const
    {
        SmBrep*  boxBrep = nullptr;
        SmStatus status  = SmApiCreateBox(SmVector3d(minCorner.x, minCorner.y, minCorner.z), dimensions.x, dimensions.y, dimensions.z, boxBrep);
        if (status != SM_SUCCESS)
        {
            SmPyRaise(status, "SmApiCreateBox", __FILE__, __LINE__);
        }
        return std::make_unique<SolidSm>(boxBrep);
    }

    std::unique_ptr<Solid> ShapeBuilderSm::createCylinder(const glm::dvec3& baseCenter, double radius, double height) const
    {
        SmBrep*  cylinderBrep = nullptr;
        SmStatus status       = SmApiCreateCylinder(SmVector3d(baseCenter.x, baseCenter.y, baseCenter.z), radius, height, cylinderBrep);
        if (status != SM_SUCCESS)
        {
            SmPyRaise(status, "SmApiCreateCylinder", __FILE__, __LINE__);
        }
        return std::make_unique<SolidSm>(cylinderBrep);
    }

    std::unique_ptr<Shape> ShapeBuilderSm::createPlanarFace(const glm::dvec3& planeOrigin, const glm::dvec3& planeNormal, const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        double normalLength = glm::length(planeNormal);
        if (normalLength < 1e-12)
        {
            throw std::runtime_error("ShapeBuilderSm::createPlanarFace: zero-length plane normal");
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
            throw std::runtime_error("ShapeBuilderSm::createPlanarFace: insufficient boundary segments");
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

    std::unique_ptr<Shape> ShapeBuilderSm::createBSplineFace(size_t numRows, size_t numCols, const std::vector<glm::dvec3>& controlPoints, const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        if (numRows < 4 || numCols < 4 || controlPoints.size() != numRows * numCols)
        {
            throw std::runtime_error("ShapeBuilderSm::createBSplineFace: invalid control point grid");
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

    std::unique_ptr<Shape> ShapeBuilderSm::createCylindricalFace(const glm::dvec3&                           origin,
                                                                 const glm::dvec3&                           axis,
                                                                 double                                      radius,
                                                                 double                                      height,
                                                                 const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        double axisLen = glm::length(axis);
        if (axisLen < 1e-12 || radius <= 1e-10 || height <= 1e-10)
        {
            throw std::runtime_error("ShapeBuilderSm::createCylindricalFace: invalid cylinder parameters");
        }

        glm::dvec3 unitAxis = axis / axisLen;
        glm::dvec3 fallback = (std::abs(unitAxis.x) < 0.9) ? glm::dvec3(1.0, 0.0, 0.0) : glm::dvec3(0.0, 1.0, 0.0);
        glm::dvec3 xAxis    = glm::normalize(glm::cross(unitAxis, fallback));
        glm::dvec3 yAxis    = glm::normalize(glm::cross(unitAxis, xAxis));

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

    std::unique_ptr<Shape> ShapeBuilderSm::createConicalFace(const glm::dvec3&                           origin,
                                                             const glm::dvec3&                           axis,
                                                             double                                      botRadius,
                                                             double                                      topRadius,
                                                             double                                      height,
                                                             const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        double axisLen = glm::length(axis);
        if (axisLen < 1e-12 || height <= 1e-10 || (botRadius <= 1e-10 && topRadius <= 1e-10))
        {
            throw std::runtime_error("ShapeBuilderSm::createConicalFace: invalid cone parameters");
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

    std::unique_ptr<Shape> ShapeBuilderSm::createSphericalFace(const glm::dvec3& center, double radius, const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        if (radius <= 1e-10)
        {
            throw std::runtime_error("ShapeBuilderSm::createSphericalFace: invalid sphere radius");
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

    std::unique_ptr<Shape> ShapeBuilderSm::createFaceFromUVCurves(SmSurface* surface, const std::vector<std::vector<glm::dvec3>>& loops) const
    {
        if (surface == nullptr)
        {
            throw std::runtime_error("ShapeBuilderSm::createFaceFromUVCurves: null surface");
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
                    throw std::runtime_error("ShapeBuilderSm::createFaceFromUVCurves: DropPoint failed");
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
                    throw std::runtime_error("ShapeBuilderSm::createFaceFromUVCurves: loop crosses periodic U seam");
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
            throw std::runtime_error("ShapeBuilderSm::createFaceFromUVCurves: insufficient boundary segments");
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

    std::unique_ptr<Shape> ShapeBuilderSm::trimSurfaceWith3dCurves(SmSurface* surface, const std::vector<std::vector<glm::dvec3>>& loops) const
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
            throw std::runtime_error("ShapeBuilderSm::trimSurfaceWith3dCurves: insufficient boundary segments");
        }

        SmBrep*  faceBrep = nullptr;
        SmStatus status   = SmApiTrimSurfaceWith3dCurves(surface, curveLoops, curves3d, faceBrep);
        if (status != SM_SUCCESS || faceBrep == nullptr)
        {
            SmPyRaise(status, "SmApiTrimSurfaceWith3dCurves", __FILE__, __LINE__);
        }

        return std::make_unique<SolidSm>(faceBrep);
    }
}
