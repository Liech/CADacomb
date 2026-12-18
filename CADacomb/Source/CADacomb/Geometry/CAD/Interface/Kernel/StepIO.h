#pragma once

#include "CADacomb/Geometry/CAD/Interface/Topology/Shape.h"
#include <glm/glm.hpp>
#include <istream>
#include <memory>
#include <ostream>
#include <string>
#include <vector>

namespace CADacomb::CAD
{
    // Reads and writes B-Rep shapes using the STEP file and stream format.
    class StepIO
    {
      public:
        StepIO();
        virtual ~StepIO();

        virtual std::vector<std::unique_ptr<Shape>> loadStepFile(const std::string& filePath) const                                                                           = 0;
        virtual std::vector<std::unique_ptr<Shape>> loadStepStream(std::istream& inputStream) const                                                                           = 0;
        virtual void saveStepFile(const Shape& shape, const std::string& filePath, const std::string& productName, const glm::dmat4& transformation = glm::dmat4(1.0)) const  = 0;
        virtual void saveStepStream(const Shape& shape, std::ostream& outputStream, const std::string& productName, const glm::dmat4& transformation = glm::dmat4(1.0)) const = 0;
    };
}
