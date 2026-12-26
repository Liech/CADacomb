#include "CADacomb/Simulation/Physics/Jolt/Shape/CollisionShapeFactoryJ.h"

#include "CADacomb/Simulation/Physics/Jolt/Shape/BoxCollisionShapeJ.h"
#include "CADacomb/Simulation/Physics/Jolt/Shape/MeshCollisionShapeJ.h"
#include "CADacomb/Simulation/Physics/Jolt/Shape/SVOCollisionShapeJ.h"

namespace CADacomb::Physics
{
    CollisionShapeFactoryJ::CollisionShapeFactoryJ() {}

    CollisionShapeFactoryJ::~CollisionShapeFactoryJ() {}

    std::shared_ptr<CollisionShape> CollisionShapeFactoryJ::createBox(const AABB3& localBounds, const glm::dmat4& localTransform, double friction, double restitution) const
    {
        return std::make_shared<BoxCollisionShapeJ>(localBounds, localTransform, friction, restitution);
    }

    std::shared_ptr<CollisionShape> CollisionShapeFactoryJ::createMesh(const Triangulation& triangulation, bool isStatic, const glm::dmat4& localTransform, double friction, double restitution) const
    {
        return std::make_shared<MeshCollisionShapeJ>(triangulation, isStatic, localTransform, friction, restitution);
    }

    std::shared_ptr<CollisionShape> CollisionShapeFactoryJ::createSVO(const SVO<bool>& svo, const AABB3& localBounds, const glm::dmat4& localTransform, double friction, double restitution) const
    {
        return std::make_shared<SVOCollisionShapeJ>(svo, localBounds, localTransform, friction, restitution);
    }
}
