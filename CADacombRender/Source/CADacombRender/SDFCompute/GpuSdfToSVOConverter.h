#pragma once

#include "CADacomb/Geometry/SDF/SdfToSVOConverter.h"

#include <cstdint>
#include <memory>
#include <string>

namespace Vulcant
{
    class VulcantDevice;
}

namespace CADacomb::Render
{
    // GPU compute implementation of SdfToSVOConverter using Slang compute shaders via Vulcant.
    class GpuSdfToSVOConverter final : public CADacomb::SdfToSVOConverter
    {
      public:
        GpuSdfToSVOConverter(Vulcant::VulcantDevice& deviceInput);
        virtual ~GpuSdfToSVOConverter();

        std::unique_ptr<CADacomb::SVO<bool>> convert(const CADacomb::Sdf& sdf, uint32_t dimension, std::string& outError) override;

      private:
        static std::string buildClassifyShaderSource(const CADacomb::Sdf& sdf);
        static std::string buildEvalBlockShaderSource(const CADacomb::Sdf& sdf);
        static uint32_t    allocateNodeBlock(CADacomb::PagedVector<CADacomb::SVONode<bool>>& nodes, std::vector<uint32_t>& freeBlocks);

        Vulcant::VulcantDevice& device;
    };
}
