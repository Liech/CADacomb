#pragma once

#include "CADacomb/Scene/SceneGraph/Port/Port.h"

namespace CADacomb::SceneGraph
{
    // Female zero-dimensional Base port holding a fixed local transformation matrix for one connection.
    class FixedPort final : public Port
    {
      public:
        FixedPort();
        virtual ~FixedPort();

        std::string getClassName() const override;
        std::string getType() const override;
        size_t      getDimensionCount() const override;
        PortGender  getGender() const override;
        size_t      getMaxAttachments() const override;
        size_t      getMaxLinks() const override;
        bool        isRoadblock() const override;
        glm::dmat4  portToMatrix(const std::vector<double>& parameters) const override;

        nlohmann::json toJson() const override;
        void           fromJson(const nlohmann::json& json) override;

        const glm::dmat4& getTransformation() const;
        void              setTransformation(const glm::dmat4& transformation);

      private:
        glm::dmat4 transformation = glm::dmat4(1.0);
    };
}
