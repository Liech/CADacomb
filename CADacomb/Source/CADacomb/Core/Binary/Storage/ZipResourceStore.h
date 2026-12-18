#pragma once

#include "CADacomb/Core/Binary/Storage/ResourceStore.h"
#include "CADacomb/Core/Util/Compression/Compression.h"

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace CADacomb
{
    // ResourceStore storing entries in a ZIP archive compressed through Compression.
    class ZipResourceStore : public ResourceStore
    {
      public:
        ZipResourceStore();
        virtual ~ZipResourceStore();

        std::string          write(const std::string& key, const std::vector<uint8_t>& data) override;
        std::vector<uint8_t> read(const std::string& key) const override;
        bool                 exists(const std::string& key) const override;
        bool                 remove(const std::string& key) override;

        std::vector<uint8_t> toBytes() const;
        void                 fromBytes(const std::vector<uint8_t>& bytes);

        void saveToFile(const std::string& filePath) const;
        void loadFromFile(const std::string& filePath);

        void   clear();
        size_t getEntryCount() const;

      private:
        std::unique_ptr<Compression>                compression;
        std::map<std::string, std::vector<uint8_t>> entries;
    };
}
