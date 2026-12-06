#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace CADacomb
{
    // Abstract interface for compressing and decompressing named binary entries into an archive.
    class Compression
    {
      public:
        Compression();
        virtual ~Compression();

        virtual std::vector<uint8_t>                        compress(const std::map<std::string, std::vector<uint8_t>>& entries) const = 0;
        virtual std::map<std::string, std::vector<uint8_t>> decompress(const std::vector<uint8_t>& archiveData) const                  = 0;
    };
}
