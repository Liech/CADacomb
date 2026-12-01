#pragma once

#include "CADacomb/Scene/SceneGraph/Port/Port.h"

namespace CADacomb::SceneGraph
{
    // Female 16-dimensional parametric port evaluating a full 4x4 transform matrix from connection parameters.
    class MatrixPort : public Port
    {
      public:
        MatrixPort();
        virtual ~MatrixPort();

        std::string         getClassName() const override;
        std::string         getType() const override;
        size_t              getDimensionCount() const override;
        PortGender          getGender() const override;
        size_t              getMaxAttachments() const override;
        size_t              getMaxLinks() const override;
        std::vector<double> getDefaultParameters() const override;
        glm::dmat4          evaluate(const std::vector<double>& parameters) const override;

        static std::vector<double> toParameters(const glm::dmat4& matrix);
        static glm::dmat4          fromParameters(const std::vector<double>& parameters);
    };
}
