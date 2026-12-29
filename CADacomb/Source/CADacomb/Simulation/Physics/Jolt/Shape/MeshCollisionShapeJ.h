#pragma once

#include "CADacomb/Simulation/Physics/Jolt/Shape/CollisionShapeJ.h"

namespace CADacomb
{
    class Triangulation;
}

namespace JPH
{
    class PhysicsMaterial;
}

namespace CADacomb::Physics
{
    // Jolt triangle-mesh (static) or convex-hull (dynamic) collision shape built from a Triangulation.
    class MeshCollisionShapeJ final : public CollisionShapeJ
    {
      public:
        MeshCollisionShapeJ(const Triangulation& triangulation, bool isStatic, const glm::dmat4& localTransform, double friction, double restitution);
        virtual ~MeshCollisionShapeJ();

      private:
        static JPH::RefConst<JPH::Shape> buildMeshShape(const Triangulation& triangulation, const glm::dmat4& localScale, bool isStatic, const JPH::PhysicsMaterial* material);
    };
}
