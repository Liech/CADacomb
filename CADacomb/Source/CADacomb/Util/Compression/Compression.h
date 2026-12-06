#pragma once

#include <cstdint>
#include <vector>

namespace CADacomb
{
    // Abstract interface for lossless binary buffer compression and decompression.
    class Compression
    {
      public:
        Compression();
        virtual ~Compression();

        virtual std::vector<uint8_t> compress(const std::vector<uint8_t>& data) const             = 0;
        virtual std::vector<uint8_t> decompress(const std::vector<uint8_t>& compressedData) const = 0;
    };
}
