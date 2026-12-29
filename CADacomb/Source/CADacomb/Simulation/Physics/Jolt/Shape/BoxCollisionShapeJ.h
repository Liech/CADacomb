#pragma once

#include "CADacomb/Simulation/Physics/Jolt/Shape/CollisionShapeJ.h"

namespace CADacomb
{
    class AABB3;
}

namespace CADacomb::Physics
{
    // Jolt box collision shape built from local AABB bounds and a local transform.
    class BoxCollisionShapeJ final : public CollisionShapeJ
    {
      public:
        BoxCollisionShapeJ(const AABB3& localBounds, const glm::dmat4& localTransform, double friction, double restitution);
        virtual ~BoxCollisionShapeJ();
    };
}
