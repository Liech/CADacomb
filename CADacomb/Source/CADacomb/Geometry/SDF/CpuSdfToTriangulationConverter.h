#pragma once

#include "CADacomb/Geometry/SDF/SdfToTriangulationConverter.h"

#include <cstdint>
#include <memory>
#include <string>

namespace CADacomb
{
    // CPU implementation of SdfToTriangulationConverter using Lua formula evaluation and SurfaceNets.
    class CpuSdfToTriangulationConverter final : public SdfToTriangulationConverter
    {
      public:
        CpuSdfToTriangulationConverter();
        virtual ~CpuSdfToTriangulationConverter();

        std::unique_ptr<Triangulation> convert(const Sdf& sdf, uint32_t resolution, std::string& outError) override;
    };
}
