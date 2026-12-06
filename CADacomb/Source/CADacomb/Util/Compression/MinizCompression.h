#pragma once

#include "CADacomb/Util/Compression/Compression.h"

namespace CADacomb
{
    // Lossless binary compression implementation backed by miniz zlib streams.
    class MinizCompression : public Compression
    {
      public:
        MinizCompression();
        explicit MinizCompression(int compressionLevel);
        virtual ~MinizCompression();

        std::vector<uint8_t> compress(const std::vector<uint8_t>& data) const override;
        std::vector<uint8_t> decompress(const std::vector<uint8_t>& compressedData) const override;

        int  getCompressionLevel() const;
        void setCompressionLevel(int level);

      private:
        int compressionLevel = 6;
    };
}
