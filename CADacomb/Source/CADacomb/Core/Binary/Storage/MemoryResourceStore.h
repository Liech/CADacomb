#pragma once

#include "CADacomb/Core/Binary/Storage/ResourceStore.h"

#include <unordered_map>

namespace CADacomb
{
    // In-memory ResourceStore backed by an unordered map for tests and transient snapshots.
    class MemoryResourceStore final : public ResourceStore
    {
      public:
        MemoryResourceStore();
        virtual ~MemoryResourceStore();

        std::string          write(const std::string& key, const std::vector<uint8_t>& data) override;
        std::vector<uint8_t> read(const std::string& key) const override;
        bool                 exists(const std::string& key) const override;
        bool                 remove(const std::string& key) override;

        size_t getSizeInBytes() const;

      private:
        std::unordered_map<std::string, std::vector<uint8_t>> resources;
    };
}
