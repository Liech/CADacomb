#pragma once

#include <glm/glm.hpp>
#include <memory>

namespace CADacomb
{
    class AABB3;
    class Triangulation;

    template<typename T>
    class SVO;
}

namespace CADacomb::Physics
{
    class CollisionShape;

    // Abstract factory creating backend-specific CollisionShape instances for rigid bodies.
    class CollisionShapeFactory
    {
      public:
        CollisionShapeFactory();
        virtual ~CollisionShapeFactory();

        virtual std::shared_ptr<CollisionShape> createBox(const AABB3&      localBounds,
                                                          const glm::dmat4& localTransform = glm::dmat4(1.0),
                                                          double            friction       = 0.2,
                                                          double            restitution    = 0.0) const = 0;

        virtual std::shared_ptr<CollisionShape> createMesh(const Triangulation& triangulation,
                                                           bool                 isStatic,
                                                           const glm::dmat4&    localTransform = glm::dmat4(1.0),
                                                           double               friction       = 0.2,
                                                           double               restitution    = 0.0) const = 0;

        virtual std::shared_ptr<CollisionShape> createSVO(const SVO<bool>&  svo,
                                                          const AABB3&      localBounds,
                                                          const glm::dmat4& localTransform = glm::dmat4(1.0),
                                                          double            friction       = 0.2,
                                                          double            restitution    = 0.0) const = 0;
    };
}
