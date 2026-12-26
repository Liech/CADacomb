#include "CADacomb/Simulation/Physics/Jolt/Shape/BoxCollisionShapeJ.h"

#include "CADacomb/Core/Util/AABB3.h"
#include "CADacomb/Simulation/Physics/Jolt/RigidBodyJ.h"
#include "CADacomb/Simulation/Physics/Jolt/Shape/PhysicsMaterialJ.h"

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <algorithm>

namespace CADacomb::Physics
{
    BoxCollisionShapeJ::BoxCollisionShapeJ(const AABB3& localBounds, const glm::dmat4& localTransform, double friction, double restitution)
      : CollisionShapeJ(localTransform, friction, restitution)
    {
        glm::dvec3 subPos;
        glm::dquat subRot;
        glm::dmat4 subScale;
        RigidBodyJ::decomposeTransformation(localTransform, subPos, subRot, subScale);

        AABB3                               scaledBounds = localBounds.transformed(subScale);
        glm::dvec3                          halfD        = glm::max(scaledBounds.getSize() * 0.5, glm::dvec3(1e-4));
        JPH::Vec3                           halfExt(static_cast<float>(halfD.x), static_cast<float>(halfD.y), static_cast<float>(halfD.z));
        float                               convexRad = std::min({ JPH::cDefaultConvexRadius, halfExt.GetX() * 0.5f, halfExt.GetY() * 0.5f, halfExt.GetZ() * 0.5f });
        JPH::RefConst<JPH::PhysicsMaterial> material  = new PhysicsMaterialJ(static_cast<float>(friction), static_cast<float>(restitution));
        JPH::RefConst<JPH::Shape>           boxShape  = new JPH::BoxShape(halfExt, convexRad, material.GetPtr());

        subPos += subRot * scaledBounds.getCenter();
        setBuiltShape(boxShape, subPos, subRot);
    }

    BoxCollisionShapeJ::~BoxCollisionShapeJ() {}
}
