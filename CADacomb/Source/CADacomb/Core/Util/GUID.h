#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace CADacomb
{
    // 128-bit globally unique identifier stored as 16 raw bytes with string and byte conversions.
    class GUID final
    {
      public:
        GUID();
        GUID(const std::array<uint8_t, 16>& bytes);
        GUID(const std::string& value);
        virtual ~GUID();

        static GUID random();
        static GUID fromString(const std::string& value);
        static GUID fromBytes(const std::array<uint8_t, 16>& bytes);
        static GUID fromBytes(const std::vector<uint8_t>& bytes);

        std::string                    toString() const;
        const std::array<uint8_t, 16>& toBytes() const;
        std::vector<uint8_t>           toByteVector() const;
        bool                           isEmpty() const;

        bool operator==(const GUID& other) const;
        bool operator!=(const GUID& other) const;
        bool operator<(const GUID& other) const;

      private:
        static uint8_t parseHexNibble(char ch);
        static uint8_t parseHexByte(char high, char low);

        std::array<uint8_t, 16> bytes;
    };
}
