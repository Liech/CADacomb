#pragma once

#include <glm/glm.hpp>

namespace CADacomb::Physics
{
    // Abstract physics collision shape with local transform and surface material properties.
    class CollisionShape
    {
      public:
        CollisionShape();
        virtual ~CollisionShape();

        virtual const glm::dmat4& getLocalTransform() const = 0;
        virtual double            getFriction() const       = 0;
        virtual double            getRestitution() const    = 0;
    };
}
