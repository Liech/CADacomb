#pragma once

#include "CADacomb/Geometry/SDF/Sdf.h"
#include "CADacomb/Geometry/Volume/SVO/SVO.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace CADacomb
{
    // Abstract interface for converting a CADacomb::Sdf into a boolean SVO, with a replaceable static instantiator.
    class SdfToSVOConverter
    {
      public:
        SdfToSVOConverter();
        virtual ~SdfToSVOConverter();

        virtual std::unique_ptr<SVO<bool>> convert(const Sdf& sdf, uint32_t dimension, std::string& outError) = 0;

        static std::unique_ptr<SdfToSVOConverter> create();
        static void                               setInstantiator(std::function<std::unique_ptr<SdfToSVOConverter>()> callback);
        static void                               resetInstantiator();

      private:
        static std::function<std::unique_ptr<SdfToSVOConverter>()> instantiator;
    };
}
