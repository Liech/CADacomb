#pragma once

#include "CADacomb/Geometry/SDF/SdfToSVOConverter.h"

#include <cstdint>
#include <memory>
#include <string>

namespace CADacomb
{
    // CPU implementation of SdfToSVOConverter using Lua formula evaluation and top-down octree pruning.
    class CpuSdfToSVOConverter final : public SdfToSVOConverter
    {
      public:
        CpuSdfToSVOConverter();
        virtual ~CpuSdfToSVOConverter();

        std::unique_ptr<SVO<bool>> convert(const Sdf& sdf, uint32_t dimension, std::string& outError) override;
    };
}
