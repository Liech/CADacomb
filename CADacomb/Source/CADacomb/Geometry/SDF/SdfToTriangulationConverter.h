#pragma once

#include "CADacomb/Geometry/SDF/Sdf.h"
#include "CADacomb/Geometry/Triangle/Triangulation.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace CADacomb
{
    // Abstract interface for converting a CADacomb::Sdf into an indexed Triangulation, with a replaceable static instantiator.
    class SdfToTriangulationConverter
    {
      public:
        SdfToTriangulationConverter();
        virtual ~SdfToTriangulationConverter();

        virtual std::unique_ptr<Triangulation> convert(const Sdf& sdf, uint32_t resolution, std::string& outError) = 0;

        static std::unique_ptr<SdfToTriangulationConverter> create();
        static void                                         setInstantiator(std::function<std::unique_ptr<SdfToTriangulationConverter>()> callback);
        static void                                         resetInstantiator();

      private:
        static std::function<std::unique_ptr<SdfToTriangulationConverter>()> instantiator;
    };
}
