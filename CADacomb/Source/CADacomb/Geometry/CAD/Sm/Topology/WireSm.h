#pragma once

#include "CADacomb/Geometry/CAD/Interface/Topology/Wire.h"
#include <memory>

class SmBrep;
class SmEdge;
class SmLoopuse;

namespace CADacomb::CAD
{
    class WireSm final : public Wire
    {
      public:
        WireSm(const std::shared_ptr<SmBrep>& brepInput, SmLoopuse* loopuseInput, bool outerWireInput);
        WireSm(const std::shared_ptr<SmBrep>& brepInput, std::vector<SmEdge*> standaloneEdgesInput, bool closedInput);
        virtual ~WireSm();

        ShapeType getShapeType() const override;
        AABB3     getAABB() const override;

        void transform(const glm::dmat4& transformationMatrix) override;
        void translate(const glm::dvec3& translationVector) override;
        void rotate(const glm::dvec3& axisOrigin, const glm::dvec3& axisDirection, double angleRadians) override;
        void scale(const glm::dvec3& centerPoint, double scaleFactor) override;

        bool isClosed() const override;
        bool isOuterWire() const override;

        std::vector<std::unique_ptr<Edge>>  getEdges() const override;
        std::vector<std::unique_ptr<Shape>> getChildren() const override;

        SmLoopuse* getLoopuse() const;

      private:
        std::shared_ptr<SmBrep> brep;
        SmLoopuse*              loopuse = nullptr;
        std::vector<SmEdge*>    standaloneEdges;
        bool                    outerWire        = true;
        bool                    standaloneClosed = false;
    };
}
