#pragma once

#include "CADacomb/Math/Interpolation/ColorTable.h"
#include "CADacomb/Geometry/Volume/SVO/SVO.h"
#include "CADacomb/Geometry/Volume/MagicaVox/VoxSceneData.h"

#include <cstdint>
#include <string>
#include <vector>

namespace CADacomb
{
    // Reads and writes MagicaVoxel (.vox) files using opengametools (ogt_vox.h).
    class VoxIO
    {
      public:
        VoxIO();
        virtual ~VoxIO();

        static VoxSceneData         loadFromBytes(const std::vector<uint8_t>& bytes);
        static VoxSceneData         loadFromFile(const std::string& filePath);
        static std::vector<uint8_t> saveToBytes(const SVO<uint8_t>& svo, const Interpolation::ColorTable& colorTable);
        static void                 saveToFile(const std::string& filePath, const SVO<uint8_t>& svo, const Interpolation::ColorTable& colorTable);

      private:
        static uint32_t nextPowerOfTwo(uint32_t value);
    };
}
