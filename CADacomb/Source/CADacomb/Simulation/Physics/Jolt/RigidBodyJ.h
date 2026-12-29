#pragma once

#include "CADacomb/Simulation/Physics/Interface/RigidBody.h"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <memory>
#include <vector>

namespace CADacomb::Physics
{
    class CollisionShapeJ;

    // Jolt Physics implementation of a simulated rigid body.
    class RigidBodyJ final : public RigidBody
    {
      public:
        RigidBodyJ(std::shared_ptr<JPH::PhysicsSystem>           physicsSystem,
                   JPH::BodyID                                   bodyId,
                   const glm::dmat4&                             localScaleTransform,
                   bool                                          isStatic,
                   std::vector<std::shared_ptr<CollisionShapeJ>> shapes = {});
        virtual ~RigidBodyJ();

        bool        isStatic() const override;
        glm::dmat4  getTransformation() const override;
        void        setTransformation(const glm::dmat4& transformation) override;
        void        notifyGeometryChanged() override;
        JPH::BodyID getBodyId() const;

        static void decomposeTransformation(const glm::dmat4& matrix, glm::dvec3& position, glm::dquat& rotation, glm::dmat4& localScale);

      private:
        std::weak_ptr<JPH::PhysicsSystem>             physicsSystem;
        JPH::BodyID                                   bodyId;
        std::vector<std::shared_ptr<CollisionShapeJ>> shapes;
        glm::dmat4                                    localScaleTransform{ 1.0 };
        bool                                          staticBody = false;
    };
}
