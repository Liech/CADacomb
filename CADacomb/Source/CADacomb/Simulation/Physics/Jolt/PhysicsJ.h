#pragma once

#include "CADacomb/Simulation/Physics/Interface/Physics.h"
#include "CADacomb/Simulation/Physics/Jolt/Filter/BroadPhaseLayerInterfaceJ.h"
#include "CADacomb/Simulation/Physics/Jolt/Filter/ObjectLayerPairFilterJ.h"
#include "CADacomb/Simulation/Physics/Jolt/Filter/ObjectVsBroadPhaseLayerFilterJ.h"
#include "CADacomb/Simulation/Physics/Jolt/JointJ.h"

#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <memory>
#include <mutex>
#include <vector>

namespace CADacomb::Physics
{
    // Jolt Physics engine implementation and instancing hub.
    class PhysicsJ : public Physics
    {
      public:
        PhysicsJ();
        virtual ~PhysicsJ();

        std::shared_ptr<RigidBody> createRigidBody(const Triangulation& triangulation, const glm::dmat4& transformation, bool isStatic) override;
        std::shared_ptr<RigidBody> createRigidBody(const SVO<bool>& svo, const AABB3& localBounds, const glm::dmat4& transformation, bool isStatic) override;
        std::shared_ptr<SoftBody>  createSoftBody(const Triangulation& triangulation,
                                                  const glm::dmat4&    transformation,
                                                  SoftBodyMode         mode,
                                                  double               mass,
                                                  double               pressure,
                                                  double               edgeCompliance,
                                                  double               bendCompliance,
                                                  double               volumeCompliance,
                                                  int                  internalResolution,
                                                  double               damping,
                                                  double               friction,
                                                  double               restitution,
                                                  int                  solverIterations) override;

        std::shared_ptr<Joint> createJoint(const std::shared_ptr<RigidBody>& bodyA,
                                           const std::shared_ptr<RigidBody>& bodyB,
                                           const glm::dmat4&                 jointWorldTransform,
                                           JointPreset                       preset = JointPreset::Fixed) override;

        void       setGravity(const glm::dvec3& gravity) override;
        glm::dvec3 getGravity() const override;

        void step(double deltaTime) override;

      private:
        static void               ensureInitialized();
        JPH::RefConst<JPH::Shape> buildShape(const Triangulation& triangulation, const glm::dmat4& localScale, bool isStatic) const;
        void                      preStepJoints();
        void                      postStepJoints(double deltaTime);

        static std::once_flag                         initOnceFlag;
        BroadPhaseLayerInterfaceJ                     broadPhaseLayerInterface;
        ObjectVsBroadPhaseLayerFilterJ                objectVsBroadPhaseLayerFilter;
        ObjectLayerPairFilterJ                        objectLayerPairFilter;
        std::vector<std::weak_ptr<JointJ>>            activeJoints;
        std::unique_ptr<JPH::TempAllocatorImpl>       tempAllocator;
        std::unique_ptr<JPH::JobSystemSingleThreaded> jobSystem;
        std::shared_ptr<JPH::PhysicsSystem>           physicsSystem;
    };
}
