#include "CurveBuilderSm.h"

#include "CADacomb/Geometry/CAD/Sm/Topology/EdgeSm.h"
#include "CADacomb/Core/Util/AABB3.h"
#include "CADacomb/Geometry/CAD/Sm/Topology/WireSm.h"
#include "SmPyError.h"
#include "ext_shared.h"
#include <SmApiCurves.h>
#include <SmApiGeneral.h>
#include <SmBSplineCurve.h>
#include <SmBrep.h>
#include <SmCircle.h>
#include <SmLine.h>
#include <cmath>
#include <stdexcept>

namespace CADacomb::CAD
{
    CurveBuilderSm::CurveBuilderSm() {}

    CurveBuilderSm::~CurveBuilderSm() {}

    std::unique_ptr<Edge> CurveBuilderSm::createLine(const glm::dvec3& start, const glm::dvec3& end) const
    {
        if (glm::length(end - start) < 1e-12)
        {
            throw std::runtime_error("CurveBuilderSm::createLine: start and end points must be distinct");
        }

        SmLine*  line   = nullptr;
        SmStatus status = SmApiCreateLineSegment(SmPoint3d(start.x, start.y, start.z), SmPoint3d(end.x, end.y, end.z), line);
        if (status != SM_SUCCESS || line == nullptr)
        {
            SmPyRaise(status, "SmApiCreateLineSegment", __FILE__, __LINE__);
        }

        return wrapSingleCurveAsEdge(line, false);
    }

    std::unique_ptr<Wire> CurveBuilderSm::createPolyline(const std::vector<glm::dvec3>& points, bool closed) const
    {
        std::vector<glm::dvec3> cleaned;
        cleaned.reserve(points.size());
        for (size_t i = 0; i < points.size(); i++)
        {
            if (cleaned.empty() || glm::length(points[i] - cleaned.back()) >= 1e-10)
            {
                cleaned.push_back(points[i]);
            }
        }
        if (closed && cleaned.size() >= 2 && glm::length(cleaned.front() - cleaned.back()) < 1e-10)
        {
            cleaned.pop_back();
        }

        size_t minPoints = closed ? 3 : 2;
        if (cleaned.size() < minPoints)
        {
            throw std::runtime_error("CurveBuilderSm::createPolyline: insufficient distinct points");
        }

        SmContext*              ctx = SmApiGetOrCreateContext();
        std::shared_ptr<SmBrep> brep(new (*ctx) SmBrep(), &smlibpy::delete_brep);

        SmShell*  shell       = nullptr;
        SmVertex* firstVertex = nullptr;
        SmStatus  vStatus     = brep->MakeShellVertex(nullptr, SmPoint3d(cleaned[0].x, cleaned[0].y, cleaned[0].z), shell, firstVertex);
        if (vStatus != SM_SUCCESS || firstVertex == nullptr)
        {
            SmPyRaise(vStatus, "SmBrep::MakeShellVertex", __FILE__, __LINE__);
        }

        std::vector<SmEdge*> edges;
        edges.reserve(closed ? cleaned.size() : cleaned.size() - 1);

        SmVertex* currVertex = firstVertex;
        for (size_t i = 0; i + 1 < cleaned.size(); i++)
        {
            const glm::dvec3& p0 = cleaned[i];
            const glm::dvec3& p1 = cleaned[i + 1];

            SmLine*  line       = nullptr;
            SmStatus lineStatus = SmApiCreateLineSegment(SmPoint3d(p0.x, p0.y, p0.z), SmPoint3d(p1.x, p1.y, p1.z), line);
            if (lineStatus != SM_SUCCESS || line == nullptr)
            {
                SmPyRaise(lineStatus, "SmApiCreateLineSegment", __FILE__, __LINE__);
            }

            SmEdge*   newEdge    = nullptr;
            SmVertex* nextVertex = nullptr;
            SmStatus  edgeStatus = brep->MakeWireEdgeVertex(nullptr, currVertex, line, line->GetNaturalInterval(), SM_OT_SAME, SmPoint3d(p1.x, p1.y, p1.z), newEdge, nextVertex);
            if (edgeStatus != SM_SUCCESS || newEdge == nullptr || nextVertex == nullptr)
            {
                SmPyRaise(edgeStatus, "SmBrep::MakeWireEdgeVertex", __FILE__, __LINE__);
            }

            edges.push_back(newEdge);
            currVertex = nextVertex;
        }

        if (closed)
        {
            const glm::dvec3& pLast  = cleaned.back();
            const glm::dvec3& pFirst = cleaned.front();

            SmLine*  closingLine = nullptr;
            SmStatus lineStatus  = SmApiCreateLineSegment(SmPoint3d(pLast.x, pLast.y, pLast.z), SmPoint3d(pFirst.x, pFirst.y, pFirst.z), closingLine);
            if (lineStatus != SM_SUCCESS || closingLine == nullptr)
            {
                SmPyRaise(lineStatus, "SmApiCreateLineSegment", __FILE__, __LINE__);
            }

            SmEdge*  closingEdge = nullptr;
            SmStatus edgeStatus  = brep->MakeWireEdge(nullptr, currVertex, firstVertex, closingLine, closingLine->GetNaturalInterval(), SM_OT_SAME, closingEdge);
            if (edgeStatus != SM_SUCCESS || closingEdge == nullptr)
            {
                SmPyRaise(edgeStatus, "SmBrep::MakeWireEdge", __FILE__, __LINE__);
            }

            edges.push_back(closingEdge);
        }

        return std::make_unique<WireSm>(brep, std::move(edges), closed);
    }

    std::unique_ptr<Wire> CurveBuilderSm::createRectangle(const glm::dvec3& origin, const glm::dvec3& xAxis, const glm::dvec3& yAxis, double width, double height) const
    {
        double xLen = glm::length(xAxis);
        double yLen = glm::length(yAxis);
        if (xLen < 1e-12 || yLen < 1e-12 || std::abs(width) < 1e-10 || std::abs(height) < 1e-10)
        {
            throw std::runtime_error("CurveBuilderSm::createRectangle: invalid axes or dimensions");
        }

        glm::dvec3 ux     = xAxis / xLen;
        glm::dvec3 normal = glm::cross(ux, yAxis / yLen);
        if (glm::length(normal) < 1e-12)
        {
            throw std::runtime_error("CurveBuilderSm::createRectangle: axes must not be collinear");
        }
        glm::dvec3 uy = glm::normalize(glm::cross(glm::normalize(normal), ux));

        glm::dvec3 p0 = origin;
        glm::dvec3 p1 = origin + ux * width;
        glm::dvec3 p2 = p1 + uy * height;
        glm::dvec3 p3 = origin + uy * height;

        return createPolyline({ p0, p1, p2, p3 }, true);
    }

    std::unique_ptr<Wire> CurveBuilderSm::createCircle(const glm::dvec3& center, const glm::dvec3& normal, double radius) const
    {
        double normalLen = glm::length(normal);
        if (normalLen < 1e-12 || radius <= 1e-10)
        {
            throw std::runtime_error("CurveBuilderSm::createCircle: invalid normal or radius");
        }

        glm::dvec3 unitNormal = normal / normalLen;
        glm::dvec3 ref        = (std::abs(unitNormal.x) < 0.9) ? glm::dvec3(1.0, 0.0, 0.0) : glm::dvec3(0.0, 1.0, 0.0);
        glm::dvec3 xAxis      = glm::normalize(glm::cross(unitNormal, ref));
        glm::dvec3 yAxis      = glm::normalize(glm::cross(unitNormal, xAxis));

        SmContext*       ctx = SmApiGetOrCreateContext();
        SmAxis2Placement placement(SmPoint3d(center.x, center.y, center.z), SmVector3d(xAxis.x, xAxis.y, xAxis.z), SmVector3d(yAxis.x, yAxis.y, yAxis.z));

        SmCircle* circle = nullptr;
        SmStatus  status = SmCircle::CreateCanonical(*ctx, placement, radius, circle);
        if (status != SM_SUCCESS || circle == nullptr)
        {
            SmPyRaise(status, "SmCircle::CreateCanonical", __FILE__, __LINE__);
        }

        SmExtent1d interval = circle->GetNaturalInterval();
        SmPoint3d  startPt;
        SmStatus   evalStatus = circle->EvaluatePoint(interval.GetMin(), startPt);
        if (evalStatus != SM_SUCCESS)
        {
            delete circle;
            SmPyRaise(evalStatus, "SmCircle::EvaluatePoint", __FILE__, __LINE__);
        }

        std::shared_ptr<SmBrep> brep(new (*ctx) SmBrep(), &smlibpy::delete_brep);
        SmShell*                shell       = nullptr;
        SmVertex*               startVertex = nullptr;
        SmStatus                vStatus     = brep->MakeShellVertex(nullptr, startPt, shell, startVertex);
        if (vStatus != SM_SUCCESS || startVertex == nullptr)
        {
            delete circle;
            SmPyRaise(vStatus, "SmBrep::MakeShellVertex", __FILE__, __LINE__);
        }

        SmEdge*  edge       = nullptr;
        SmStatus edgeStatus = brep->MakeWireEdge(nullptr, startVertex, startVertex, circle, interval, SM_OT_SAME, edge);
        if (edgeStatus != SM_SUCCESS || edge == nullptr)
        {
            SmPyRaise(edgeStatus, "SmBrep::MakeWireEdge", __FILE__, __LINE__);
        }

        return std::make_unique<WireSm>(brep, std::vector<SmEdge*>{ edge }, true);
    }

    std::unique_ptr<Edge> CurveBuilderSm::createSpline(const std::vector<glm::dvec3>& points, bool interpolate, bool closed) const
    {
        std::vector<glm::dvec3> cleaned;
        cleaned.reserve(points.size() + 1);
        for (size_t i = 0; i < points.size(); i++)
        {
            if (cleaned.empty() || glm::length(points[i] - cleaned.back()) >= 1e-10)
            {
                cleaned.push_back(points[i]);
            }
        }

        if (closed)
        {
            if (cleaned.size() < 3)
            {
                throw std::runtime_error("CurveBuilderSm::createSpline: closed spline requires at least 3 distinct points");
            }
            if (glm::length(cleaned.front() - cleaned.back()) >= 1e-10)
            {
                cleaned.push_back(cleaned.front());
            }
        }
        else if (cleaned.size() < 2)
        {
            throw std::runtime_error("CurveBuilderSm::createSpline: spline requires at least 2 distinct points");
        }

        if (cleaned.size() == 2)
        {
            SmContext*      ctx     = SmApiGetOrCreateContext();
            SmBSplineCurve* bspline = nullptr;
            SmStatus        status  = SmBSplineCurve::CreateLineSegment(*ctx, 2, SmPoint3d(cleaned[0].x, cleaned[0].y, cleaned[0].z), SmPoint3d(cleaned[1].x, cleaned[1].y, cleaned[1].z), bspline);
            if (status != SM_SUCCESS || bspline == nullptr)
            {
                SmPyRaise(status, "SmBSplineCurve::CreateLineSegment", __FILE__, __LINE__);
            }
            return wrapSingleCurveAsEdge(bspline, false);
        }

        if (cleaned.size() == 3)
        {
            glm::dvec3 mid = interpolate ? (2.0 * cleaned[1] - 0.5 * (cleaned[0] + cleaned[2])) : cleaned[1];
            glm::dvec3 p0  = cleaned[0];
            glm::dvec3 p2  = cleaned[2];
            cleaned        = { p0, (p0 + 2.0 * mid) / 3.0, (p2 + 2.0 * mid) / 3.0, p2 };
            interpolate    = false;
        }

        SmTArray<SmPoint3d> smPoints;
        smPoints.SetSize(static_cast<ULONG>(cleaned.size()));
        for (size_t i = 0; i < cleaned.size(); i++)
        {
            smPoints[static_cast<ULONG>(i)] = SmPoint3d(cleaned[i].x, cleaned[i].y, cleaned[i].z);
        }

        SmCurve* resultCurve = nullptr;
        if (interpolate)
        {
            SmStatus status = SmApiCreateCurveInterpPoints(smPoints, resultCurve, SM_CP_CHORDLENGTH);
            if (status != SM_SUCCESS || resultCurve == nullptr)
            {
                SmPyRaise(status, "SmApiCreateCurveInterpPoints", __FILE__, __LINE__);
            }
        }
        else
        {
            SmBSplineCurve* bspline = nullptr;
            SmStatus        status  = SmApiCreateCurve(smPoints, bspline);
            if (status != SM_SUCCESS || bspline == nullptr)
            {
                SmPyRaise(status, "SmApiCreateCurve", __FILE__, __LINE__);
            }
            resultCurve = bspline;
        }

        return wrapSingleCurveAsEdge(resultCurve, closed);
    }

    std::unique_ptr<Edge> CurveBuilderSm::wrapSingleCurveAsEdge(SmCurve* curve, bool closed) const
    {
        SmExtent1d interval = curve->GetNaturalInterval();
        SmPoint3d  startPt;
        SmPoint3d  endPt;
        SmStatus   startEval = curve->EvaluatePoint(interval.GetMin(), startPt);
        SmStatus   endEval   = curve->EvaluatePoint(interval.GetMax(), endPt);
        if (startEval != SM_SUCCESS || endEval != SM_SUCCESS)
        {
            delete curve;
            SmPyRaise(startEval != SM_SUCCESS ? startEval : endEval, "SmCurve::EvaluatePoint", __FILE__, __LINE__);
        }

        SmContext*              ctx = SmApiGetOrCreateContext();
        std::shared_ptr<SmBrep> brep(new (*ctx) SmBrep(), &smlibpy::delete_brep);

        SmShell*  shell       = nullptr;
        SmVertex* startVertex = nullptr;
        SmStatus  vStatus     = brep->MakeShellVertex(nullptr, startPt, shell, startVertex);
        if (vStatus != SM_SUCCESS || startVertex == nullptr)
        {
            delete curve;
            SmPyRaise(vStatus, "SmBrep::MakeShellVertex", __FILE__, __LINE__);
        }

        SmEdge* edge = nullptr;
        if (closed)
        {
            SmStatus edgeStatus = brep->MakeWireEdge(nullptr, startVertex, startVertex, curve, interval, SM_OT_SAME, edge);
            if (edgeStatus != SM_SUCCESS || edge == nullptr)
            {
                SmPyRaise(edgeStatus, "SmBrep::MakeWireEdge", __FILE__, __LINE__);
            }
        }
        else
        {
            SmVertex* endVertex  = nullptr;
            SmStatus  edgeStatus = brep->MakeWireEdgeVertex(nullptr, startVertex, curve, interval, SM_OT_SAME, endPt, edge, endVertex);
            if (edgeStatus != SM_SUCCESS || edge == nullptr)
            {
                SmPyRaise(edgeStatus, "SmBrep::MakeWireEdgeVertex", __FILE__, __LINE__);
            }
        }

        return std::make_unique<EdgeSm>(brep, edge, Orientation::Forward);
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Geometry/CAD/Sm/Kernel/KernelSm.h"
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("CurveBuilderSm/CreateLine3D")
{
    CADacomb::CAD::KernelSm              kernel;
    std::unique_ptr<CADacomb::CAD::Edge> line = kernel.getCurveBuilder().createLine(glm::dvec3(1.0, 2.0, 3.0), glm::dvec3(4.0, 6.0, 3.0));

    REQUIRE(line != nullptr);
    CHECK(line->getShapeType() == CADacomb::CAD::ShapeType::Edge);
    CHECK(line->getCurveType() == CADacomb::CAD::CurveType::Line);
    CHECK(line->getLength() == Catch::Approx(5.0).margin(1e-6));

    std::pair<double, double> range = line->getParameterRange();
    glm::dvec3                mid   = line->evaluatePoint(0.5 * (range.first + range.second));
    CHECK(mid.x == Catch::Approx(2.5).margin(1e-6));
    CHECK(mid.y == Catch::Approx(4.0).margin(1e-6));
    CHECK(mid.z == Catch::Approx(3.0).margin(1e-6));
}

TEST_CASE("CurveBuilderSm/CreatePolylineOpenAndClosed")
{
    CADacomb::CAD::KernelSm              kernel;
    std::vector<glm::dvec3>              pts  = { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(3.0, 0.0, 0.0), glm::dvec3(3.0, 4.0, 0.0) };
    std::unique_ptr<CADacomb::CAD::Wire> open = kernel.getCurveBuilder().createPolyline(pts, false);
    REQUIRE(open != nullptr);
    CHECK_FALSE(open->isClosed());
    CHECK(open->getEdges().size() == 2);

    std::unique_ptr<CADacomb::CAD::Wire> closed = kernel.getCurveBuilder().createPolyline(pts, true);
    REQUIRE(closed != nullptr);
    CHECK(closed->isClosed());
    CHECK(closed->getEdges().size() == 3);

    double perimeter = 0.0;
    for (const auto& edge : closed->getEdges())
    {
        perimeter += edge->getLength();
    }
    CHECK(perimeter == Catch::Approx(12.0).margin(1e-5));
}

TEST_CASE("CurveBuilderSm/CreateRectangleOnArbitraryPlane")
{
    CADacomb::CAD::KernelSm              kernel;
    std::unique_ptr<CADacomb::CAD::Wire> rect = kernel.getCurveBuilder().createRectangle(glm::dvec3(1.0, 2.0, 3.0), glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 1.0), 4.0, 6.0);

    REQUIRE(rect != nullptr);
    CHECK(rect->isClosed());
    std::vector<std::unique_ptr<CADacomb::CAD::Edge>> edges = rect->getEdges();
    REQUIRE(edges.size() == 4);

    double perimeter = 0.0;
    for (const auto& edge : edges)
    {
        perimeter += edge->getLength();
    }
    CHECK(perimeter == Catch::Approx(20.0).margin(1e-5));

    CADacomb::AABB3 bounds = rect->getAABB();
    CHECK(bounds.getMin().x == Catch::Approx(1.0).margin(1e-5));
    CHECK(bounds.getMax().x == Catch::Approx(5.0).margin(1e-5));
    CHECK(bounds.getMin().y == Catch::Approx(2.0).margin(1e-5));
    CHECK(bounds.getMax().y == Catch::Approx(2.0).margin(1e-5));
    CHECK(bounds.getMin().z == Catch::Approx(3.0).margin(1e-5));
    CHECK(bounds.getMax().z == Catch::Approx(9.0).margin(1e-5));
}

TEST_CASE("CurveBuilderSm/CreateCircleIn3D")
{
    CADacomb::CAD::KernelSm              kernel;
    std::unique_ptr<CADacomb::CAD::Wire> circle = kernel.getCurveBuilder().createCircle(glm::dvec3(0.0, 5.0, 0.0), glm::dvec3(0.0, 1.0, 0.0), 3.0);

    REQUIRE(circle != nullptr);
    CHECK(circle->isClosed());
    std::vector<std::unique_ptr<CADacomb::CAD::Edge>> edges = circle->getEdges();
    REQUIRE(edges.size() == 1);
    CHECK(edges[0]->getCurveType() == CADacomb::CAD::CurveType::Circle);
    CHECK(edges[0]->getLength() == Catch::Approx(2.0 * 3.14159265358979323846 * 3.0).epsilon(1e-4));

    std::pair<double, double> range = edges[0]->getParameterRange();
    glm::dvec3                pt    = edges[0]->evaluatePoint(0.5 * (range.first + range.second));
    CHECK(pt.y == Catch::Approx(5.0).margin(1e-5));
    CHECK(glm::length(pt - glm::dvec3(0.0, 5.0, 0.0)) == Catch::Approx(3.0).margin(1e-5));
}

TEST_CASE("CurveBuilderSm/CreateFreeform3DSplineInterpolatingAndControlPoints")
{
    CADacomb::CAD::KernelSm kernel;
    std::vector<glm::dvec3> pts = { glm::dvec3(0.0, 0.0, 0.0), glm::dvec3(1.0, 2.0, 1.0), glm::dvec3(3.0, 1.0, 2.5), glm::dvec3(5.0, 3.0, 4.0) };

    std::unique_ptr<CADacomb::CAD::Edge> interpSpline = kernel.getCurveBuilder().createSpline(pts, true, false);
    REQUIRE(interpSpline != nullptr);
    CHECK(interpSpline->getCurveType() == CADacomb::CAD::CurveType::BSpline);
    CHECK(interpSpline->getLength() > glm::length(pts.back() - pts.front()));

    std::pair<double, double> range  = interpSpline->getParameterRange();
    glm::dvec3                pStart = interpSpline->evaluatePoint(range.first);
    glm::dvec3                pEnd   = interpSpline->evaluatePoint(range.second);
    CHECK(glm::length(pStart - pts.front()) == Catch::Approx(0.0).margin(1e-5));
    CHECK(glm::length(pEnd - pts.back()) == Catch::Approx(0.0).margin(1e-5));

    std::unique_ptr<CADacomb::CAD::Edge> cpSpline = kernel.getCurveBuilder().createSpline(pts, false, false);
    REQUIRE(cpSpline != nullptr);
    CHECK(cpSpline->getCurveType() == CADacomb::CAD::CurveType::BSpline);
    CHECK(cpSpline->getLength() > 0.0);

    std::unique_ptr<CADacomb::CAD::Edge> closedSpline = kernel.getCurveBuilder().createSpline(pts, true, true);
    REQUIRE(closedSpline != nullptr);
    std::pair<double, double> cRange = closedSpline->getParameterRange();
    CHECK(glm::length(closedSpline->evaluatePoint(cRange.first) - closedSpline->evaluatePoint(cRange.second)) == Catch::Approx(0.0).margin(1e-4));
}
#endif
