#include "WireSm.h"

#include "BrepTransformSm.h"
#include "CADacomb/Core/Util/AABB3.h"
#include "EdgeSm.h"
#include "SmPyError.h"
#include <SmApiQueries.h>
#include <SmEdgeuse.h>
#include <SmLoopuse.h>

namespace CADacomb::CAD
{
    WireSm::WireSm(const std::shared_ptr<SmBrep>& brepInput, SmLoopuse* loopuseInput, bool outerWireInput)
      : brep(brepInput)
      , loopuse(loopuseInput)
      , outerWire(outerWireInput)
    {
    }

    WireSm::WireSm(const std::shared_ptr<SmBrep>& brepInput, std::vector<SmEdge*> standaloneEdgesInput, bool closedInput)
      : brep(brepInput)
      , loopuse(nullptr)
      , standaloneEdges(std::move(standaloneEdgesInput))
      , outerWire(true)
      , standaloneClosed(closedInput)
    {
    }

    WireSm::~WireSm() {}

    ShapeType WireSm::getShapeType() const
    {
        return ShapeType::Wire;
    }

    AABB3 WireSm::getAABB() const
    {
        if (loopuse != nullptr)
        {
            SmExtent3d box;
            SmStatus   status = loopuse->CalculateBoundingBox(box);
            if (status != SM_SUCCESS)
            {
                SmPyRaise(status, "SmLoopuse::CalculateBoundingBox", __FILE__, __LINE__);
            }
            SmPoint3d minCorner = box.GetMin();
            SmPoint3d maxCorner = box.GetMax();
            return AABB3(glm::dvec3(minCorner.x, minCorner.y, minCorner.z), glm::dvec3(maxCorner.x, maxCorner.y, maxCorner.z));
        }

        SmPoint3d minCorner;
        SmPoint3d maxCorner;
        SmStatus  status = SmApiBrepBoundingBox(brep.get(), TRUE, minCorner, maxCorner);
        if (status != SM_SUCCESS)
        {
            SmPyRaise(status, "SmApiBrepBoundingBox", __FILE__, __LINE__);
        }
        return AABB3(glm::dvec3(minCorner.x, minCorner.y, minCorner.z), glm::dvec3(maxCorner.x, maxCorner.y, maxCorner.z));
    }

    void WireSm::transform(const glm::dmat4& transformationMatrix)
    {
        BrepTransformSm::transform(brep.get(), transformationMatrix);
    }

    void WireSm::translate(const glm::dvec3& translationVector)
    {
        BrepTransformSm::translate(brep.get(), translationVector);
    }

    void WireSm::rotate(const glm::dvec3& axisOrigin, const glm::dvec3& axisDirection, double angleRadians)
    {
        BrepTransformSm::rotate(brep.get(), axisOrigin, axisDirection, angleRadians);
    }

    void WireSm::scale(const glm::dvec3& centerPoint, double scaleFactor)
    {
        BrepTransformSm::scale(brep.get(), centerPoint, scaleFactor);
    }

    bool WireSm::isClosed() const
    {
        if (loopuse != nullptr)
        {
            return loopuse->IsClosedPtrs() != FALSE;
        }
        return standaloneClosed;
    }

    bool WireSm::isOuterWire() const
    {
        return outerWire;
    }

    std::vector<std::unique_ptr<Edge>> WireSm::getEdges() const
    {
        std::vector<std::unique_ptr<Edge>> edges;
        if (loopuse != nullptr)
        {
            SmTArray<SmEdgeuse*> edgeuses;
            loopuse->GetEdgeuses(edgeuses);
            edges.reserve(edgeuses.GetSize());
            for (ULONG index = 0; index < edgeuses.GetSize(); index++)
            {
                SmEdgeuse*  edgeuse     = edgeuses[index];
                Orientation orientation = (edgeuse->GetOrientation() == SM_OT_SAME) ? Orientation::Forward : Orientation::Reversed;
                edges.push_back(std::make_unique<EdgeSm>(brep, edgeuse->GetEdge(), orientation));
            }
            return edges;
        }

        edges.reserve(standaloneEdges.size());
        for (size_t index = 0; index < standaloneEdges.size(); index++)
        {
            edges.push_back(std::make_unique<EdgeSm>(brep, standaloneEdges[index], Orientation::Forward));
        }
        return edges;
    }

    std::vector<std::unique_ptr<Shape>> WireSm::getChildren() const
    {
        std::vector<std::unique_ptr<Edge>>  edges = getEdges();
        std::vector<std::unique_ptr<Shape>> children;
        children.reserve(edges.size());
        for (size_t index = 0; index < edges.size(); index++)
        {
            children.push_back(std::move(edges[index]));
        }
        return children;
    }

    SmLoopuse* WireSm::getLoopuse() const
    {
        return loopuse;
    }
}
