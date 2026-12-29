#pragma once

#include "CADacomb/Simulation/Physics/Interface/CollisionShape.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace CADacomb::Physics
{
    // Base Jolt implementation of CollisionShape holding a built JPH::Shape, local pose, and surface properties.
    class CollisionShapeJ : public CollisionShape
    {
      public:
        CollisionShapeJ(const glm::dmat4& localTransform, double friction, double restitution);
        virtual ~CollisionShapeJ() = 0;

        const glm::dmat4& getLocalTransform() const override;
        double            getFriction() const override;
        double            getRestitution() const override;

        const JPH::RefConst<JPH::Shape>& getJoltShape() const;
        const glm::dvec3&                getLocalPosition() const;
        const glm::dquat&                getLocalRotation() const;

        virtual bool refreshGeometry();

      protected:
        void setBuiltShape(JPH::RefConst<JPH::Shape> joltShape, const glm::dvec3& localPosition, const glm::dquat& localRotation);

      private:
        JPH::RefConst<JPH::Shape> joltShape;
        glm::dvec3                localPosition{ 0.0 };
        glm::dquat                localRotation{ 1.0, 0.0, 0.0, 0.0 };
        glm::dmat4                localTransform{ 1.0 };
        double                    friction    = 0.2;
        double                    restitution = 0.0;
    };
}
