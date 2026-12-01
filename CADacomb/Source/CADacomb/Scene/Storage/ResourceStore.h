#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace CADacomb::Scene
{
    // Abstract binary storage interface mapping string resource keys to raw byte payloads.
    class ResourceStore
    {
      public:
        ResourceStore();
        virtual ~ResourceStore();

        virtual std::string          write(const std::string& key, const std::vector<uint8_t>& data) = 0;
        virtual std::vector<uint8_t> read(const std::string& key) const                              = 0;
        virtual bool                 exists(const std::string& key) const                            = 0;
        virtual bool                 remove(const std::string& key)                                  = 0;
    };
}
