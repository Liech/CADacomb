#include "CADacomb/Simulation/Physics/Jolt/Shape/CollisionShapeJ.h"

namespace CADacomb::Physics
{
    CollisionShapeJ::CollisionShapeJ(const glm::dmat4& localTransformInput, double frictionInput, double restitutionInput)
      : localTransform(localTransformInput)
      , friction(frictionInput)
      , restitution(restitutionInput)
    {
    }

    CollisionShapeJ::~CollisionShapeJ() {}

    const glm::dmat4& CollisionShapeJ::getLocalTransform() const
    {
        return localTransform;
    }

    double CollisionShapeJ::getFriction() const
    {
        return friction;
    }

    double CollisionShapeJ::getRestitution() const
    {
        return restitution;
    }

    const JPH::RefConst<JPH::Shape>& CollisionShapeJ::getJoltShape() const
    {
        return joltShape;
    }

    const glm::dvec3& CollisionShapeJ::getLocalPosition() const
    {
        return localPosition;
    }

    const glm::dquat& CollisionShapeJ::getLocalRotation() const
    {
        return localRotation;
    }

    bool CollisionShapeJ::refreshGeometry()
    {
        return false;
    }

    void CollisionShapeJ::setBuiltShape(JPH::RefConst<JPH::Shape> joltShapeInput, const glm::dvec3& localPositionInput, const glm::dquat& localRotationInput)
    {
        joltShape     = joltShapeInput;
        localPosition = localPositionInput;
        localRotation = localRotationInput;
    }
}
