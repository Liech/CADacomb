#pragma once

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/PhysicsMaterial.h>

namespace JPH
{
    class Body;
    class SubShapeID;
}

namespace CADacomb::Physics
{
    // Per-sub-shape Jolt physics material storing surface friction and restitution with Jolt contact combine callbacks.
    class PhysicsMaterialJ : public JPH::PhysicsMaterial
    {
      public:
        JPH_OVERRIDE_NEW_DELETE

        PhysicsMaterialJ(float friction, float restitution);
        virtual ~PhysicsMaterialJ();

        const char* GetDebugName() const override;

        float getFriction() const;
        float getRestitution() const;

        static const char* getMaterialTag();
        static float       combineFriction(const JPH::Body& body1, const JPH::SubShapeID& subShapeId1, const JPH::Body& body2, const JPH::SubShapeID& subShapeId2);
        static float       combineRestitution(const JPH::Body& body1, const JPH::SubShapeID& subShapeId1, const JPH::Body& body2, const JPH::SubShapeID& subShapeId2);

      private:
        static const PhysicsMaterialJ* extractMaterial(const JPH::Body& body, const JPH::SubShapeID& subShapeId);

        float friction    = 0.2f;
        float restitution = 0.0f;
    };
}
