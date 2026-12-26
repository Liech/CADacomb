#include "CADacomb/Simulation/Physics/Jolt/Shape/SVOCollisionShapeJ.h"

#include "CADacomb/Core/Util/AABB3.h"
#include "CADacomb/Simulation/Physics/Jolt/RigidBodyJ.h"
#include "CADacomb/Simulation/Physics/Jolt/Shape/PhysicsMaterialJ.h"

namespace CADacomb::Physics
{
    SVOCollisionShapeJ::SVOCollisionShapeJ(const SVO<bool>& svo, const AABB3& localBounds, const glm::dmat4& localTransform, double friction, double restitution)
      : CollisionShapeJ(localTransform, friction, restitution)
    {
        glm::dvec3 subPos;
        glm::dquat subRot;
        glm::dmat4 subScale;
        RigidBodyJ::decomposeTransformation(localTransform, subPos, subRot, subScale);

        AABB3                               scaledBounds = localBounds.transformed(subScale);
        JPH::RefConst<JPH::PhysicsMaterial> material     = new PhysicsMaterialJ(static_cast<float>(friction), static_cast<float>(restitution));
        svoShape                                         = new SVOShapeJ(svo, scaledBounds, material);
        setBuiltShape(JPH::RefConst<JPH::Shape>(svoShape.GetPtr()), subPos, subRot);
    }

    SVOCollisionShapeJ::~SVOCollisionShapeJ() {}

    bool SVOCollisionShapeJ::refreshGeometry()
    {
        if (svoShape != nullptr)
        {
            svoShape->refreshMassProperties();
            return true;
        }
        return false;
    }
}
