#include "CADacomb/Simulation/Physics/Jolt/PhysicsJ.h"

#include "CADacomb/Geometry/Triangle/Triangulation.h"
#include "CADacomb/Simulation/Physics/Jolt/JointJ.h"
#include "CADacomb/Simulation/Physics/Jolt/RigidBodyJ.h"
#include "CADacomb/Simulation/Physics/Jolt/SVOShapeJ.h"
#include "CADacomb/Simulation/Physics/Jolt/Shape/CollisionShapeFactoryJ.h"
#include "CADacomb/Simulation/Physics/Jolt/Shape/CollisionShapeJ.h"
#include "CADacomb/Simulation/Physics/Jolt/Shape/PhysicsMaterialJ.h"
#include "CADacomb/Simulation/Physics/Jolt/SoftBody/BalloonSoftBodyBuilderJ.h"
#include "CADacomb/Simulation/Physics/Jolt/SoftBody/InternalStrutsSoftBodyBuilderJ.h"
#include "CADacomb/Simulation/Physics/Jolt/SoftBody/SoftBodyBuilderJ.h"
#include "CADacomb/Simulation/Physics/Jolt/SoftBody/VolumetricSoftBodyBuilderJ.h"
#include "CADacomb/Simulation/Physics/Jolt/SoftBodyJ.h"

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/Memory.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <Jolt/RegisterTypes.h>
#include <algorithm>
#include <cmath>

namespace CADacomb::Physics
{
    std::once_flag PhysicsJ::initOnceFlag;

    PhysicsJ::PhysicsJ()
    {
        ensureInitialized();

        const JPH::uint maxBodies             = 10240;
        const JPH::uint numBodyMutexes        = 0;
        const JPH::uint maxBodyPairs          = 65536;
        const JPH::uint maxContactConstraints = 10240;
        const JPH::uint tempAllocatorBytes    = 10 * 1024 * 1024;
        const JPH::uint maxJobs               = 2048;

        shapeFactory  = std::make_unique<CollisionShapeFactoryJ>();
        tempAllocator = std::make_unique<JPH::TempAllocatorImpl>(tempAllocatorBytes);
        jobSystem     = std::make_unique<JPH::JobSystemSingleThreaded>(maxJobs);
        physicsSystem = std::make_shared<JPH::PhysicsSystem>();
        physicsSystem->Init(maxBodies, numBodyMutexes, maxBodyPairs, maxContactConstraints, broadPhaseLayerInterface, objectVsBroadPhaseLayerFilter, objectLayerPairFilter);
        physicsSystem->SetGravity(JPH::Vec3(0.0f, -9.81f, 0.0f));
        physicsSystem->SetCombineFriction(&PhysicsMaterialJ::combineFriction);
        physicsSystem->SetCombineRestitution(&PhysicsMaterialJ::combineRestitution);
    }

    PhysicsJ::~PhysicsJ() {}

    void PhysicsJ::ensureInitialized()
    {
        std::call_once(initOnceFlag,
                       []()
                       {
                           JPH::RegisterDefaultAllocator();
                           if (!JPH::Factory::sInstance)
                           {
                               JPH::Factory::sInstance = new JPH::Factory();
                           }
                           JPH::RegisterTypes();
                           SVOShapeJ::registerCollisionDispatch();
                       });
    }

    const CollisionShapeFactory& PhysicsJ::getShapeFactory() const
    {
        return *shapeFactory;
    }

    std::shared_ptr<RigidBody> PhysicsJ::createRigidBody(const std::vector<std::shared_ptr<CollisionShape>>& shapes, const glm::dmat4& transformation, bool isStatic)
    {
        if (shapes.empty())
        {
            return nullptr;
        }

        glm::dvec3 position;
        glm::dquat rotation;
        glm::dmat4 bodyLocalScale;
        RigidBodyJ::decomposeTransformation(transformation, position, rotation, bodyLocalScale);

        glm::dvec3 bodyScale(glm::length(glm::dvec3(bodyLocalScale[0])), glm::length(glm::dvec3(bodyLocalScale[1])), glm::length(glm::dvec3(bodyLocalScale[2])));
        bool       hasBodyScale = glm::length(bodyScale - glm::dvec3(1.0)) > 1e-6;

        std::vector<JPH::RefConst<JPH::Shape>>        subShapes;
        std::vector<glm::dvec3>                       subPositions;
        std::vector<glm::dquat>                       subRotations;
        std::vector<std::shared_ptr<CollisionShapeJ>> ownedShapes;
        subShapes.reserve(shapes.size());
        subPositions.reserve(shapes.size());
        subRotations.reserve(shapes.size());
        ownedShapes.reserve(shapes.size());

        for (const std::shared_ptr<CollisionShape>& shape : shapes)
        {
            auto shapeJ = std::dynamic_pointer_cast<CollisionShapeJ>(shape);
            if (!shapeJ || shapeJ->getJoltShape() == nullptr)
            {
                continue;
            }

            JPH::RefConst<JPH::Shape> joltSubShape = shapeJ->getJoltShape();
            glm::dvec3                subPos       = shapeJ->getLocalPosition();
            glm::dquat                subRot       = shapeJ->getLocalRotation();

            if (hasBodyScale)
            {
                subPos = glm::dvec3(bodyLocalScale * glm::dvec4(subPos, 1.0));
                JPH::ScaledShapeSettings        scaledSettings(joltSubShape, JPH::Vec3(static_cast<float>(bodyScale.x), static_cast<float>(bodyScale.y), static_cast<float>(bodyScale.z)));
                JPH::ShapeSettings::ShapeResult scaledResult = scaledSettings.Create();
                if (scaledResult.IsValid())
                {
                    joltSubShape = scaledResult.Get();
                }
            }

            ownedShapes.push_back(shapeJ);
            subShapes.push_back(joltSubShape);
            subPositions.push_back(subPos);
            subRotations.push_back(subRot);
        }

        if (subShapes.empty())
        {
            return nullptr;
        }

        JPH::RefConst<JPH::Shape> rootShape;
        if (subShapes.size() == 1)
        {
            const glm::dvec3& subPos      = subPositions[0];
            const glm::dquat& subRot      = subRotations[0];
            bool              hasOffset   = glm::length(subPos) > 1e-6;
            bool              hasRotation = std::abs(subRot.w) < (1.0 - 1e-6);
            if (hasOffset || hasRotation)
            {
                JPH::RotatedTranslatedShapeSettings rtSettings(JPH::Vec3(static_cast<float>(subPos.x), static_cast<float>(subPos.y), static_cast<float>(subPos.z)),
                                                               JPH::Quat(static_cast<float>(subRot.x), static_cast<float>(subRot.y), static_cast<float>(subRot.z), static_cast<float>(subRot.w)),
                                                               subShapes[0]);
                JPH::ShapeSettings::ShapeResult     rtResult = rtSettings.Create();
                if (!rtResult.IsValid())
                {
                    return nullptr;
                }
                rootShape = rtResult.Get();
            }
            else
            {
                rootShape = subShapes[0];
            }
        }
        else
        {
            JPH::StaticCompoundShapeSettings compoundSettings;
            for (size_t i = 0; i < subShapes.size(); i++)
            {
                const glm::dvec3& subPos = subPositions[i];
                const glm::dquat& subRot = subRotations[i];
                compoundSettings.AddShape(JPH::Vec3(static_cast<float>(subPos.x), static_cast<float>(subPos.y), static_cast<float>(subPos.z)),
                                          JPH::Quat(static_cast<float>(subRot.x), static_cast<float>(subRot.y), static_cast<float>(subRot.z), static_cast<float>(subRot.w)),
                                          subShapes[i]);
            }
            JPH::ShapeSettings::ShapeResult compoundResult = compoundSettings.Create(*tempAllocator);
            if (!compoundResult.IsValid())
            {
                return nullptr;
            }
            rootShape = compoundResult.Get();
        }

        JPH::EMotionType motionType  = isStatic ? JPH::EMotionType::Static : JPH::EMotionType::Dynamic;
        JPH::ObjectLayer objectLayer = isStatic ? ObjectLayerPairFilterJ::nonMovingLayer : ObjectLayerPairFilterJ::movingLayer;

        JPH::BodyCreationSettings settings(rootShape,
                                           JPH::RVec3(static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(position.z)),
                                           JPH::Quat(static_cast<float>(rotation.x), static_cast<float>(rotation.y), static_cast<float>(rotation.z), static_cast<float>(rotation.w)),
                                           motionType,
                                           objectLayer);
        settings.mAllowSleeping = false;

        JPH::BodyInterface& bodyInterface = physicsSystem->GetBodyInterface();
        JPH::BodyID         bodyId        = bodyInterface.CreateAndAddBody(settings, isStatic ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);

        return std::make_shared<RigidBodyJ>(physicsSystem, bodyId, bodyLocalScale, isStatic, std::move(ownedShapes));
    }

    std::shared_ptr<SoftBody> PhysicsJ::createSoftBody(const Triangulation& triangulation,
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
                                                       int                  solverIterations)
    {
        glm::dvec3 position;
        glm::dquat rotation;
        glm::dmat4 localScale;
        RigidBodyJ::decomposeTransformation(transformation, position, rotation, localScale);

        std::unique_ptr<SoftBodyBuilderJ> builder;
        if (mode == SoftBodyMode::InternalStruts)
        {
            builder = std::make_unique<InternalStrutsSoftBodyBuilderJ>();
        }
        else if (mode == SoftBodyMode::Volumetric)
        {
            builder = std::make_unique<VolumetricSoftBodyBuilderJ>();
        }
        else
        {
            builder = std::make_unique<BalloonSoftBodyBuilderJ>();
        }

        std::vector<size_t>                   originalToWelded;
        JPH::Ref<JPH::SoftBodySharedSettings> sharedSettings = builder->build(triangulation, localScale, mass, edgeCompliance, bendCompliance, volumeCompliance, internalResolution, originalToWelded);

        JPH::SoftBodyCreationSettings creationSettings(sharedSettings,
                                                       JPH::RVec3(static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(position.z)),
                                                       JPH::Quat(static_cast<float>(rotation.x), static_cast<float>(rotation.y), static_cast<float>(rotation.z), static_cast<float>(rotation.w)),
                                                       ObjectLayerPairFilterJ::movingLayer);
        creationSettings.mNumIterations        = static_cast<JPH::uint32>(std::max(1, solverIterations));
        creationSettings.mLinearDamping        = static_cast<float>(std::max(0.0, damping));
        creationSettings.mFriction             = static_cast<float>(std::max(0.0, friction));
        creationSettings.mRestitution          = static_cast<float>(std::clamp(restitution, 0.0, 1.0));
        creationSettings.mPressure             = builder->resolvePressure(pressure);
        creationSettings.mUpdatePosition       = true;
        creationSettings.mMakeRotationIdentity = false;
        creationSettings.mAllowSleeping        = false;

        JPH::BodyInterface& bodyInterface = physicsSystem->GetBodyInterface();
        JPH::BodyID         bodyId        = bodyInterface.CreateAndAddSoftBody(creationSettings, JPH::EActivation::Activate);

        return std::make_shared<SoftBodyJ>(physicsSystem, bodyId, localScale, originalToWelded);
    }

    std::shared_ptr<Joint> PhysicsJ::createJoint(const std::shared_ptr<RigidBody>& bodyA, const std::shared_ptr<RigidBody>& bodyB, const glm::dmat4& jointWorldTransform, JointPreset preset)
    {
        auto bodyAJ = std::dynamic_pointer_cast<RigidBodyJ>(bodyA);
        auto bodyBJ = std::dynamic_pointer_cast<RigidBodyJ>(bodyB);
        if (!bodyAJ && !bodyBJ)
        {
            return nullptr;
        }

        const JPH::BodyLockInterfaceNoLock& lockInterface = physicsSystem->GetBodyLockInterfaceNoLock();
        JPH::Body*                          joltBodyA     = bodyAJ ? lockInterface.TryGetBody(bodyAJ->getBodyId()) : &JPH::Body::sFixedToWorld;
        JPH::Body*                          joltBodyB     = bodyBJ ? lockInterface.TryGetBody(bodyBJ->getBodyId()) : &JPH::Body::sFixedToWorld;
        if (!joltBodyA || !joltBodyB)
        {
            return nullptr;
        }

        auto joint = std::make_shared<JointJ>(physicsSystem, *joltBodyA, *joltBodyB, jointWorldTransform, preset);
        activeJoints.push_back(joint);
        return joint;
    }

    void PhysicsJ::setGravity(const glm::dvec3& gravity)
    {
        physicsSystem->SetGravity(JPH::Vec3(static_cast<float>(gravity.x), static_cast<float>(gravity.y), static_cast<float>(gravity.z)));
    }

    glm::dvec3 PhysicsJ::getGravity() const
    {
        JPH::Vec3 g = physicsSystem->GetGravity();
        return glm::dvec3(static_cast<double>(g.GetX()), static_cast<double>(g.GetY()), static_cast<double>(g.GetZ()));
    }

    void PhysicsJ::step(double deltaTime)
    {
        if (deltaTime <= 0.0)
        {
            return;
        }
        const float  fixedStep = 1.0f / 60.0f;
        const double ratio     = deltaTime / static_cast<double>(fixedStep);
        const int    numSteps  = static_cast<int>(std::round(ratio));
        if (numSteps >= 1 && std::abs(ratio - static_cast<double>(numSteps)) < 1e-3)
        {
            for (int i = 0; i < numSteps; i++)
            {
                preStepJoints();
                physicsSystem->Update(fixedStep, 1, tempAllocator.get(), jobSystem.get());
                postStepJoints(static_cast<double>(fixedStep));
            }
            return;
        }

        preStepJoints();
        int collisionSteps = std::max(1, static_cast<int>(std::ceil(ratio)));
        physicsSystem->Update(static_cast<float>(deltaTime), collisionSteps, tempAllocator.get(), jobSystem.get());
        postStepJoints(deltaTime);
    }

    void PhysicsJ::preStepJoints()
    {
        auto it = activeJoints.begin();
        while (it != activeJoints.end())
        {
            if (auto joint = it->lock())
            {
                joint->preStepSoftLimits();
                it++;
            }
            else
            {
                it = activeJoints.erase(it);
            }
        }
    }

    void PhysicsJ::postStepJoints(double deltaTime)
    {
        auto it = activeJoints.begin();
        while (it != activeJoints.end())
        {
            if (auto joint = it->lock())
            {
                joint->postStepFeedbackAndBreaking(deltaTime);
                it++;
            }
            else
            {
                it = activeJoints.erase(it);
            }
        }
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Geometry/Triangle/BaseShapeGenerator.h"

#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

TEST_CASE("PhysicsJ/DynamicBodyFallsAndCollidesWithStaticFloor")
{
    std::unique_ptr<CADacomb::Physics::Physics>     physics = std::make_unique<CADacomb::Physics::PhysicsJ>();
    const CADacomb::Physics::CollisionShapeFactory& factory = physics->getShapeFactory();

    CADacomb::Triangulation floorMesh = CADacomb::BaseShapeGenerator::box(20.0f, 1.0f, 20.0f);
    glm::dmat4              floorTf   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, -1.0, 0.0));
    auto                    floorBody = physics->createRigidBody({ factory.createMesh(floorMesh, true) }, floorTf, true);

    CADacomb::Triangulation cubeMesh = CADacomb::BaseShapeGenerator::cube();
    glm::dmat4              cubeTf   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 3.0, 0.0));
    auto                    cubeBody = physics->createRigidBody({ factory.createMesh(cubeMesh, false) }, cubeTf, false);

    REQUIRE(floorBody->isStatic());
    REQUIRE_FALSE(cubeBody->isStatic());

    for (int i = 0; i < 60; i++)
    {
        physics->step(1.0 / 60.0);
    }

    glm::dmat4 floorAfter = floorBody->getTransformation();
    glm::dmat4 cubeAfter  = cubeBody->getTransformation();

    CHECK(floorAfter == floorTf);
    CHECK(cubeAfter[3].y < 3.0);
    CHECK(cubeAfter[3].y > -0.5);
}

TEST_CASE("PhysicsJ/JoltIsBuiltCrossPlatformDeterministic")
{
#ifdef JPH_CROSS_PLATFORM_DETERMINISTIC
    SUCCEED("Jolt was built with JPH_CROSS_PLATFORM_DETERMINISTIC.");
#else
    FAIL("Jolt must be built with the 'deterministic' vcpkg feature (JPH_CROSS_PLATFORM_DETERMINISTIC) for replicated command streams.");
#endif
}

TEST_CASE("PhysicsJ/IdenticalSimulationsProduceBitIdenticalTransforms")
{
    CADacomb::Triangulation floorMesh = CADacomb::BaseShapeGenerator::box(20.0f, 1.0f, 20.0f);
    glm::dmat4              floorTf   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, -1.0, 0.0));
    CADacomb::Triangulation cubeMesh  = CADacomb::BaseShapeGenerator::cube();
    glm::dmat4              cubeTf    = glm::rotate(glm::translate(glm::dmat4(1.0), glm::dvec3(0.3, 3.0, 0.1)), 0.7, glm::dvec3(1.0, 1.0, 0.0));

    glm::dmat4 results[2];
    for (int run = 0; run < 2; run++)
    {
        std::unique_ptr<CADacomb::Physics::Physics> physics = std::make_unique<CADacomb::Physics::PhysicsJ>();
        auto                                        floor   = physics->createRigidBody({ physics->getShapeFactory().createMesh(floorMesh, true) }, floorTf, true);
        auto                                        cube    = physics->createRigidBody({ physics->getShapeFactory().createMesh(cubeMesh, false) }, cubeTf, false);
        for (int i = 0; i < 120; i++)
        {
            physics->step(1.0 / 60.0);
        }
        results[run] = cube->getTransformation();
    }

    CHECK(results[0] == results[1]);
}

TEST_CASE("PhysicsJ/IncrementalStepsMatchSingleMergedStep")
{
    CADacomb::Triangulation floorMesh = CADacomb::BaseShapeGenerator::box(20.0f, 1.0f, 20.0f);
    glm::dmat4              floorTf   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, -1.0, 0.0));
    CADacomb::Triangulation cubeMesh  = CADacomb::BaseShapeGenerator::cube();
    glm::dmat4              cubeTf    = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 3.0, 0.0));

    std::unique_ptr<CADacomb::Physics::Physics> incrementalPhysics = std::make_unique<CADacomb::Physics::PhysicsJ>();
    auto                                        incFloor           = incrementalPhysics->createRigidBody({ incrementalPhysics->getShapeFactory().createMesh(floorMesh, true) }, floorTf, true);
    auto                                        incCube            = incrementalPhysics->createRigidBody({ incrementalPhysics->getShapeFactory().createMesh(cubeMesh, false) }, cubeTf, false);
    for (int i = 0; i < 45; i++)
    {
        incrementalPhysics->step(1.0 / 60.0);
    }

    std::unique_ptr<CADacomb::Physics::Physics> mergedPhysics = std::make_unique<CADacomb::Physics::PhysicsJ>();
    auto                                        mrgFloor      = mergedPhysics->createRigidBody({ mergedPhysics->getShapeFactory().createMesh(floorMesh, true) }, floorTf, true);
    auto                                        mrgCube       = mergedPhysics->createRigidBody({ mergedPhysics->getShapeFactory().createMesh(cubeMesh, false) }, cubeTf, false);
    mergedPhysics->step(45.0 / 60.0);

    CHECK(incCube->getTransformation() == mrgCube->getTransformation());
}

TEST_CASE("PhysicsJ/SVOColliderAndDynamicSVOModification")
{
    std::unique_ptr<CADacomb::Physics::Physics>     physics = std::make_unique<CADacomb::Physics::PhysicsJ>();
    const CADacomb::Physics::CollisionShapeFactory& factory = physics->getShapeFactory();

    CADacomb::SVO<bool> floorSvo(16, false);
    for (int x = 0; x < 16; x++)
    {
        for (int z = 0; z < 16; z++)
        {
            floorSvo.setVoxel(glm::ivec3(x, 7, z), true);
        }
    }
    CADacomb::AABB3 floorBounds(glm::dvec3(-8.0, -8.0, -8.0), glm::dvec3(8.0, 8.0, 8.0));
    auto            floorBody = physics->createRigidBody({ factory.createSVO(floorSvo, floorBounds) }, glm::dmat4(1.0), true);

    CADacomb::SVO<bool> fallingSvo(4, true);
    CADacomb::AABB3     fallingBounds(glm::dvec3(-0.5, -0.5, -0.5), glm::dvec3(0.5, 0.5, 0.5));
    glm::dmat4          fallingStart = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 2.0, 0.0));
    auto                fallingBody  = physics->createRigidBody({ factory.createSVO(fallingSvo, fallingBounds) }, fallingStart, false);

    physics->step(1.0);
    double restingY = fallingBody->getTransformation()[3].y;
    CHECK(restingY < 1.5);
    CHECK(restingY > -0.2);

    for (int x = 0; x < 16; x++)
    {
        for (int z = 0; z < 16; z++)
        {
            floorSvo.setVoxel(glm::ivec3(x, 7, z), false);
        }
    }
    floorBody->notifyGeometryChanged();

    physics->step(1.0);
    double fallenThroughY = fallingBody->getTransformation()[3].y;
    CHECK(fallenThroughY < -2.0);
}

TEST_CASE("PhysicsJ/SoftBodyDeformsAndSettlesOnStaticFloor")
{
    std::unique_ptr<CADacomb::Physics::Physics> physics = std::make_unique<CADacomb::Physics::PhysicsJ>();

    CADacomb::Triangulation floorMesh = CADacomb::BaseShapeGenerator::box(20.0f, 1.0f, 20.0f);
    glm::dmat4              floorTf   = glm::translate(glm::dmat4(1.0), glm::dvec3(-10.0, -1.0, -10.0));
    auto                    floorBody = physics->createRigidBody({ physics->getShapeFactory().createMesh(floorMesh, true) }, floorTf, true);

    CADacomb::Triangulation softMesh = CADacomb::BaseShapeGenerator::sphere(12, 12, 1.0f);
    glm::dmat4              softTf   = glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 1.8, 0.0));
    auto                    softBody = physics->createSoftBody(softMesh, softTf, CADacomb::Physics::SoftBodyMode::Balloon, 1.0, 1500.0, 0.0001, 0.001, 0.0001, 4, 0.2, 0.3, 0.0, 10);

    std::vector<glm::dvec3> initialVerts = softBody->getDeformedVertices();
    REQUIRE(initialVerts.size() == softMesh.vertices.size());

    physics->step(1.0);

    glm::dmat4              afterTf    = softBody->getTransformation();
    std::vector<glm::dvec3> afterVerts = softBody->getDeformedVertices();
    REQUIRE(afterVerts.size() == softMesh.vertices.size());
    CHECK(afterTf[3].y < 1.8);
    CHECK(afterTf[3].y > -0.5);

    bool anyVertexDeformed = false;
    for (size_t i = 0; i < initialVerts.size(); i++)
    {
        if (glm::distance(initialVerts[i], afterVerts[i]) > 1e-4)
        {
            anyVertexDeformed = true;
            break;
        }
    }
    CHECK(anyVertexDeformed);
}

TEST_CASE("PhysicsJ/SoftBodyInternalStrutsAndVolumetricModes")
{
    std::unique_ptr<CADacomb::Physics::Physics> physics = std::make_unique<CADacomb::Physics::PhysicsJ>();

    CADacomb::Triangulation floorMesh = CADacomb::BaseShapeGenerator::box(20.0f, 1.0f, 20.0f);
    glm::dmat4              floorTf   = glm::translate(glm::dmat4(1.0), glm::dvec3(-10.0, -1.0, -10.0));
    auto                    floorBody = physics->createRigidBody({ physics->getShapeFactory().createMesh(floorMesh, true) }, floorTf, true);

    CADacomb::Triangulation softMesh = CADacomb::BaseShapeGenerator::sphere(10, 10, 1.0f);
    glm::dmat4              strutsTf = glm::translate(glm::dmat4(1.0), glm::dvec3(-2.5, 1.8, 0.0));
    auto                    strutsSb = physics->createSoftBody(softMesh, strutsTf, CADacomb::Physics::SoftBodyMode::InternalStruts, 1.0, 0.0, 0.0001, 0.001, 0.0002, 4, 0.2, 0.4, 0.0, 12);

    glm::dmat4 volTf = glm::translate(glm::dmat4(1.0), glm::dvec3(2.5, 1.8, 0.0));
    auto       volSb = physics->createSoftBody(softMesh, volTf, CADacomb::Physics::SoftBodyMode::Volumetric, 1.0, 0.0, 0.0001, 0.001, 0.0002, 4, 0.2, 0.4, 0.0, 12);

    physics->step(1.0);

    CHECK(strutsSb->getDeformedVertices().size() == softMesh.vertices.size());
    CHECK(strutsSb->getTransformation()[3].y < 1.8);
    CHECK(strutsSb->getTransformation()[3].y > -0.5);

    CHECK(volSb->getDeformedVertices().size() == softMesh.vertices.size());
    CHECK(volSb->getTransformation()[3].y < 1.8);
    CHECK(volSb->getTransformation()[3].y > -0.5);
}

TEST_CASE("PhysicsJ/BoxCollisionShapeFallsAndCollides")
{
    std::unique_ptr<CADacomb::Physics::Physics>     physics = std::make_unique<CADacomb::Physics::PhysicsJ>();
    const CADacomb::Physics::CollisionShapeFactory& factory = physics->getShapeFactory();

    CADacomb::AABB3                                                 floorBox(glm::dvec3(-10.0, -0.5, -10.0), glm::dvec3(10.0, 0.5, 10.0));
    std::vector<std::shared_ptr<CADacomb::Physics::CollisionShape>> floorShapes = { factory.createBox(floorBox, glm::dmat4(1.0), 0.5, 0.0) };
    auto                                                            floorBody   = physics->createRigidBody(floorShapes, glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, -0.5, 0.0)), true);
    REQUIRE(floorBody != nullptr);

    CADacomb::AABB3                                                 dynBox(glm::dvec3(-0.5, -0.5, -0.5), glm::dvec3(0.5, 0.5, 0.5));
    std::vector<std::shared_ptr<CADacomb::Physics::CollisionShape>> dynShapes = { factory.createBox(dynBox, glm::dmat4(1.0), 0.5, 0.0) };
    glm::dmat4                                                      startTf   = glm::rotate(glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 3.0, 0.0)), glm::radians(30.0), glm::dvec3(0.0, 0.0, 1.0));
    auto                                                            dynBody   = physics->createRigidBody(dynShapes, startTf, false);
    REQUIRE(dynBody != nullptr);

    physics->step(1.5);

    double restingY = dynBody->getTransformation()[3].y;
    CHECK(restingY < 2.0);
    CHECK(restingY > 0.3);
}

TEST_CASE("PhysicsJ/CompoundRigidBodyWithMultipleBoxes")
{
    std::unique_ptr<CADacomb::Physics::Physics>     physics = std::make_unique<CADacomb::Physics::PhysicsJ>();
    const CADacomb::Physics::CollisionShapeFactory& factory = physics->getShapeFactory();

    CADacomb::AABB3                                                 floorBox(glm::dvec3(-10.0, -0.5, -10.0), glm::dvec3(10.0, 0.5, 10.0));
    std::vector<std::shared_ptr<CADacomb::Physics::CollisionShape>> floorShapes = { factory.createBox(floorBox, glm::dmat4(1.0), 0.5, 0.0) };
    auto                                                            floorBody   = physics->createRigidBody(floorShapes, glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, -0.5, 0.0)), true);
    REQUIRE(floorBody != nullptr);

    CADacomb::AABB3                                                 partBox(glm::dvec3(-0.5, -0.5, -0.5), glm::dvec3(0.5, 0.5, 0.5));
    std::vector<std::shared_ptr<CADacomb::Physics::CollisionShape>> compoundShapes = { factory.createBox(partBox, glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, -1.0, 0.0)), 0.5, 0.0),
                                                                                       factory.createBox(partBox, glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 1.0, 0.0)), 0.5, 0.0) };
    auto                                                            compoundBody   = physics->createRigidBody(compoundShapes, glm::translate(glm::dmat4(1.0), glm::dvec3(0.0, 4.0, 0.0)), false);
    REQUIRE(compoundBody != nullptr);

    physics->step(1.5);

    double restingY = compoundBody->getTransformation()[3].y;
    // Lower box extends to local y = -1.5, so body origin should settle around y = 1.5.
    CHECK(restingY > 1.2);
    CHECK(restingY < 1.9);
}

TEST_CASE("PhysicsJ/PerSubShapeRestitution")
{
    std::unique_ptr<CADacomb::Physics::Physics>     physics = std::make_unique<CADacomb::Physics::PhysicsJ>();
    const CADacomb::Physics::CollisionShapeFactory& factory = physics->getShapeFactory();

    CADacomb::AABB3                                                 laneBox(glm::dvec3(-2.5, -0.5, -2.5), glm::dvec3(2.5, 0.5, 2.5));
    std::vector<std::shared_ptr<CADacomb::Physics::CollisionShape>> floorShapes = { factory.createBox(laneBox, glm::translate(glm::dmat4(1.0), glm::dvec3(-4.0, -0.5, 0.0)), 0.5, 0.0),
                                                                                    factory.createBox(laneBox, glm::translate(glm::dmat4(1.0), glm::dvec3(4.0, -0.5, 0.0)), 0.5, 0.95) };
    auto                                                            floorBody   = physics->createRigidBody(floorShapes, glm::dmat4(1.0), true);
    REQUIRE(floorBody != nullptr);

    CADacomb::AABB3                                                 ballBox(glm::dvec3(-0.4, -0.4, -0.4), glm::dvec3(0.4, 0.4, 0.4));
    std::vector<std::shared_ptr<CADacomb::Physics::CollisionShape>> ballShapes = { factory.createBox(ballBox, glm::dmat4(1.0), 0.5, 0.0) };
    auto                                                            deadBall   = physics->createRigidBody(ballShapes, glm::translate(glm::dmat4(1.0), glm::dvec3(-4.0, 4.0, 0.0)), false);
    auto                                                            bouncyBall = physics->createRigidBody(ballShapes, glm::translate(glm::dmat4(1.0), glm::dvec3(4.0, 4.0, 0.0)), false);
    REQUIRE(deadBall != nullptr);
    REQUIRE(bouncyBall != nullptr);

    double deadMinY       = 4.0;
    double deadMaxAfter   = 0.0;
    double bounceMinY     = 4.0;
    double bounceMaxAfter = 0.0;
    bool   deadHit        = false;
    bool   bounceHit      = false;

    for (int i = 0; i < 120; i++)
    {
        physics->step(1.0 / 60.0);
        double dy = deadBall->getTransformation()[3].y;
        double by = bouncyBall->getTransformation()[3].y;

        if (!deadHit)
        {
            if (dy < deadMinY)
            {
                deadMinY = dy;
            }
            else if (dy < 1.0)
            {
                deadHit = true;
            }
        }
        else
        {
            deadMaxAfter = std::max(deadMaxAfter, dy);
        }

        if (!bounceHit)
        {
            if (by < bounceMinY)
            {
                bounceMinY = by;
            }
            else if (by < 1.0)
            {
                bounceHit = true;
            }
        }
        else
        {
            bounceMaxAfter = std::max(bounceMaxAfter, by);
        }
    }

    CHECK(bounceHit);
    CHECK(bounceMaxAfter > deadMaxAfter + 1.0);
}

TEST_CASE("PhysicsJ/PerSubShapeFriction")
{
    std::unique_ptr<CADacomb::Physics::Physics>     physics = std::make_unique<CADacomb::Physics::PhysicsJ>();
    const CADacomb::Physics::CollisionShapeFactory& factory = physics->getShapeFactory();

    CADacomb::AABB3                                                 laneBox(glm::dvec3(-2.0, -0.5, -10.0), glm::dvec3(2.0, 0.5, 10.0));
    std::vector<std::shared_ptr<CADacomb::Physics::CollisionShape>> rampShapes = { factory.createBox(laneBox, glm::translate(glm::dmat4(1.0), glm::dvec3(-3.0, -0.5, 0.0)), 0.01, 0.0),
                                                                                   factory.createBox(laneBox, glm::translate(glm::dmat4(1.0), glm::dvec3(3.0, -0.5, 0.0)), 1.0, 0.0) };
    glm::dmat4                                                      rampTf     = glm::rotate(glm::dmat4(1.0), glm::radians(25.0), glm::dvec3(1.0, 0.0, 0.0));
    auto                                                            rampBody   = physics->createRigidBody(rampShapes, rampTf, true);
    REQUIRE(rampBody != nullptr);

    CADacomb::AABB3                                                 sledBox(glm::dvec3(-0.5, -0.5, -0.5), glm::dvec3(0.5, 0.5, 0.5));
    std::vector<std::shared_ptr<CADacomb::Physics::CollisionShape>> sledShapes = { factory.createBox(sledBox, glm::dmat4(1.0), 0.5, 0.0) };

    glm::dmat4 iceStart  = rampTf * glm::translate(glm::dmat4(1.0), glm::dvec3(-3.0, 0.6, -5.0));
    glm::dmat4 gripStart = rampTf * glm::translate(glm::dmat4(1.0), glm::dvec3(3.0, 0.6, -5.0));
    auto       iceSled   = physics->createRigidBody(sledShapes, iceStart, false);
    auto       gripSled  = physics->createRigidBody(sledShapes, gripStart, false);
    REQUIRE(iceSled != nullptr);
    REQUIRE(gripSled != nullptr);

    physics->step(1.0);

    glm::dmat4 invRamp    = glm::inverse(rampTf);
    double     iceLocalZ  = glm::dvec3(invRamp * glm::dvec4(glm::dvec3(iceSled->getTransformation()[3]), 1.0)).z;
    double     gripLocalZ = glm::dvec3(invRamp * glm::dvec4(glm::dvec3(gripSled->getTransformation()[3]), 1.0)).z;

    CHECK(iceLocalZ > gripLocalZ + 0.5);
}
#endif
