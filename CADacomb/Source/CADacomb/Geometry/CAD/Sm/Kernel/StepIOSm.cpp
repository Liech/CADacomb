#include "StepIOSm.h"

#include "CADacomb/Geometry/CAD/Sm/Step/StepReaderSm.h"
#include "CADacomb/Geometry/CAD/Interface/Topology/Shape.h"
#include "CADacomb/Geometry/CAD/Sm/Step/StepWriterSm.h"

namespace CADacomb::CAD
{
    StepIOSm::StepIOSm() {}

    StepIOSm::~StepIOSm() {}

    std::vector<std::unique_ptr<Shape>> StepIOSm::loadStepFile(const std::string& filePath) const
    {
        StepReaderSm reader;
        return reader.loadFile(filePath);
    }

    std::vector<std::unique_ptr<Shape>> StepIOSm::loadStepStream(std::istream& inputStream) const
    {
        StepReaderSm reader;
        return reader.loadStream(inputStream);
    }

    void StepIOSm::saveStepFile(const Shape& shape, const std::string& filePath, const std::string& productName, const glm::dmat4& transformation) const
    {
        StepWriterSm writer;
        writer.writeShape(shape, filePath, productName, transformation);
    }

    void StepIOSm::saveStepStream(const Shape& shape, std::ostream& outputStream, const std::string& productName, const glm::dmat4& transformation) const
    {
        StepWriterSm writer;
        writer.writeShape(shape, outputStream, productName, transformation);
    }
}
