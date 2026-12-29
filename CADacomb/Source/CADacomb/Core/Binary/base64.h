#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace CADacomb
{
    class base64 final
    {
      public:
        static std::string                base64_encode(const unsigned char* data, size_t len);
        static std::vector<unsigned char> base64_decode(const std::string& in);
    };
}