#pragma once

#include "CADacomb/Geometry/CAD/Interface/Kernel/StepIO.h"

namespace CADacomb::CAD
{
    // SMLib-backed STEP file and stream serializer.
    class StepIOSm final : public StepIO
    {
      public:
        StepIOSm();
        virtual ~StepIOSm();

        std::vector<std::unique_ptr<Shape>> loadStepFile(const std::string& filePath) const override;
        std::vector<std::unique_ptr<Shape>> loadStepStream(std::istream& inputStream) const override;
        void saveStepFile(const Shape& shape, const std::string& filePath, const std::string& productName, const glm::dmat4& transformation = glm::dmat4(1.0)) const override;
        void saveStepStream(const Shape& shape, std::ostream& outputStream, const std::string& productName, const glm::dmat4& transformation = glm::dmat4(1.0)) const override;
    };
}
