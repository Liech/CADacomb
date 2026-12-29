#pragma once

#include "CADacomb/Scene/SceneGraph/Port/Port.h"

namespace CADacomb::SceneGraph
{
    // Male zero-dimensional origin connector for attaching base assets to a Base matrix port.
    class OriginPort final : public Port
    {
      public:
        OriginPort();
        virtual ~OriginPort();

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
