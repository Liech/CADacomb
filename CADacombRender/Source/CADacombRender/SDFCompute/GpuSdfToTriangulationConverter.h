#pragma once

#include "CADacomb/Geometry/SDF/SdfToTriangulationConverter.h"

#include <cstdint>
#include <memory>
#include <string>

namespace Vulcant
{
    class VulcantDevice;
}

namespace CADacomb::Render
{
    // GPU compute implementation of SdfToTriangulationConverter using a Slang compute shader and SurfaceNets.
    class GpuSdfToTriangulationConverter final : public CADacomb::SdfToTriangulationConverter
    {
      public:
        GpuSdfToTriangulationConverter(Vulcant::VulcantDevice& deviceInput);
        virtual ~GpuSdfToTriangulationConverter();

        std::unique_ptr<CADacomb::Triangulation> convert(const CADacomb::Sdf& sdf, uint32_t resolution, std::string& outError) override;

      private:
        static std::string buildGridShaderSource(const CADacomb::Sdf& sdf);

        Vulcant::VulcantDevice& device;
    };
}
