#pragma once

#include "CADacomb/Core/Util/Compression/Compression.h"

namespace CADacomb
{
    // Lossless ZIP archive compression implementation backed by miniz.
    class MinizCompression : public Compression
    {
      public:
        MinizCompression();
        explicit MinizCompression(int compressionLevel);
        virtual ~MinizCompression();

        std::vector<uint8_t>                        compress(const std::map<std::string, std::vector<uint8_t>>& entries) const override;
        std::map<std::string, std::vector<uint8_t>> decompress(const std::vector<uint8_t>& archiveData) const override;

        int  getCompressionLevel() const;
        void setCompressionLevel(int level);

      private:
        int compressionLevel = 6;
    };
}
