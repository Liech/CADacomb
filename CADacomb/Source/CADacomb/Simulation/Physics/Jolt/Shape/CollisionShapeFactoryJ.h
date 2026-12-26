#pragma once

#include "CADacomb/Simulation/Physics/Interface/CollisionShapeFactory.h"

namespace CADacomb::Physics
{
    // Jolt implementation of CollisionShapeFactory dispatching to Box, Mesh, and SVO shape builders.
    class CollisionShapeFactoryJ : public CollisionShapeFactory
    {
      public:
        CollisionShapeFactoryJ();
        virtual ~CollisionShapeFactoryJ();

        std::shared_ptr<CollisionShape> createBox(const AABB3&      localBounds,
                                                  const glm::dmat4& localTransform = glm::dmat4(1.0),
                                                  double            friction       = 0.2,
                                                  double            restitution    = 0.0) const override;

        std::shared_ptr<CollisionShape> createMesh(const Triangulation& triangulation,
                                                   bool                 isStatic,
                                                   const glm::dmat4&    localTransform = glm::dmat4(1.0),
                                                   double               friction       = 0.2,
                                                   double               restitution    = 0.0) const override;

        std::shared_ptr<CollisionShape> createSVO(const SVO<bool>&  svo,
                                                  const AABB3&      localBounds,
                                                  const glm::dmat4& localTransform = glm::dmat4(1.0),
                                                  double            friction       = 0.2,
                                                  double            restitution    = 0.0) const override;
    };
}
