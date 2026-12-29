#pragma once

#include "CADacomb/Scene/SceneGraph/Port/Port.h"

namespace CADacomb::SceneGraph
{
    // Female zero-dimensional Base connector; relative transforms are stored on PortConnection::localOffset.
    class BasePort final : public Port
    {
      public:
        BasePort();
        virtual ~BasePort();

        std::string getClassName() const override;
        std::string getType() const override;
        size_t      getDimensionCount() const override;
        PortGender  getGender() const override;
        size_t      getMaxAttachments() const override;
        size_t      getMaxLinks() const override;
        bool        isRoadblock() const override;
        glm::dmat4  portToMatrix(const std::vector<double>& parameters) const override;
    };
}
