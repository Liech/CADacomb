#include "CADacomb/Simulation/Physics/Jolt/Shape/PhysicsMaterialJ.h"

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/Shape/SubShapeID.h>
#include <algorithm>
#include <cmath>
#include <cstring>

namespace CADacomb::Physics
{
    PhysicsMaterialJ::PhysicsMaterialJ(float frictionInput, float restitutionInput)
      : friction(std::max(0.0f, frictionInput))
      , restitution(std::clamp(restitutionInput, 0.0f, 1.0f))
    {
    }

    PhysicsMaterialJ::~PhysicsMaterialJ() {}

    const char* PhysicsMaterialJ::GetDebugName() const
    {
        return getMaterialTag();
    }

    float PhysicsMaterialJ::getFriction() const
    {
        return friction;
    }

    float PhysicsMaterialJ::getRestitution() const
    {
        return restitution;
    }

    const char* PhysicsMaterialJ::getMaterialTag()
    {
        return "CADacombPhysicsMaterial";
    }

    const PhysicsMaterialJ* PhysicsMaterialJ::extractMaterial(const JPH::Body& body, const JPH::SubShapeID& subShapeId)
    {
        const JPH::Shape* shape = body.GetShape();
        if (shape == nullptr)
        {
            return nullptr;
        }

        const JPH::PhysicsMaterial* mat = shape->GetMaterial(subShapeId);
        if (mat != nullptr && mat != JPH::PhysicsMaterial::sDefault.GetPtr() && std::strcmp(mat->GetDebugName(), getMaterialTag()) == 0)
        {
            return static_cast<const PhysicsMaterialJ*>(mat);
        }
        return nullptr;
    }

    float PhysicsMaterialJ::combineFriction(const JPH::Body& body1, const JPH::SubShapeID& subShapeId1, const JPH::Body& body2, const JPH::SubShapeID& subShapeId2)
    {
        if (!body1.IsRigidBody() || !body2.IsRigidBody())
        {
            return std::sqrt(std::max(0.0f, body1.GetFriction()) * std::max(0.0f, body2.GetFriction()));
        }
        const PhysicsMaterialJ* mat1 = extractMaterial(body1, subShapeId1);
        const PhysicsMaterialJ* mat2 = extractMaterial(body2, subShapeId2);
        float                   f1   = mat1 ? mat1->getFriction() : body1.GetFriction();
        float                   f2   = mat2 ? mat2->getFriction() : body2.GetFriction();
        return std::sqrt(std::max(0.0f, f1) * std::max(0.0f, f2));
    }

    float PhysicsMaterialJ::combineRestitution(const JPH::Body& body1, const JPH::SubShapeID& subShapeId1, const JPH::Body& body2, const JPH::SubShapeID& subShapeId2)
    {
        if (!body1.IsRigidBody() || !body2.IsRigidBody())
        {
            return std::max(body1.GetRestitution(), body2.GetRestitution());
        }
        const PhysicsMaterialJ* mat1 = extractMaterial(body1, subShapeId1);
        const PhysicsMaterialJ* mat2 = extractMaterial(body2, subShapeId2);
        float                   r1   = mat1 ? mat1->getRestitution() : body1.GetRestitution();
        float                   r2   = mat2 ? mat2->getRestitution() : body2.GetRestitution();
        return std::max(r1, r2);
    }
}
