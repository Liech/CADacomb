#pragma once

#include "CADacomb/Simulation/Physics/Jolt/SVOShapeJ.h"
#include "CADacomb/Simulation/Physics/Jolt/Shape/CollisionShapeJ.h"

namespace CADacomb
{
    class AABB3;

    template<typename T>
    class SVO;
}

namespace CADacomb::Physics
{
    // Jolt SVO collision shape supporting live voxel updates via refreshGeometry().
    class SVOCollisionShapeJ final : public CollisionShapeJ
    {
      public:
        SVOCollisionShapeJ(const SVO<bool>& svo, const AABB3& localBounds, const glm::dmat4& localTransform, double friction, double restitution);
        virtual ~SVOCollisionShapeJ();

        bool refreshGeometry() override;

      private:
        JPH::Ref<SVOShapeJ> svoShape;
    };
}
