#include "GUID.h"

#include "CADacomb/Core/Util/Random.h"

#include <cstddef>
#include <stdexcept>

namespace CADacomb
{
    GUID::GUID()
    {
        bytes.fill(0);
    }

    GUID::GUID(const std::array<uint8_t, 16>& bytesInput)
      : bytes(bytesInput)
    {
    }

    GUID::GUID(const std::string& value)
      : bytes(fromString(value).bytes)
    {
    }

    GUID::~GUID() {}

    GUID GUID::random()
    {
        uint64_t part1 = Random::current().nextUint64();
        uint64_t part2 = Random::current().nextUint64();

        part1 = (part1 & 0xFFFFFFFFFFFF0FFFULL) | 0x0000000000004000ULL;
        part2 = (part2 & 0x3FFFFFFFFFFFFFFFULL) | 0x8000000000000000ULL;

        std::array<uint8_t, 16> rawBytes{};
        for (size_t i = 0; i < 8; i++)
        {
            rawBytes[i]     = static_cast<uint8_t>((part1 >> ((7 - i) * 8)) & 0xFFULL);
            rawBytes[i + 8] = static_cast<uint8_t>((part2 >> ((7 - i) * 8)) & 0xFFULL);
        }

        return GUID(rawBytes);
    }

    GUID GUID::fromString(const std::string& value)
    {
        if (value.empty())
        {
            return GUID();
        }

        std::array<uint8_t, 16> parsed{};
        if (value.size() == 36)
        {
            if (value[8] != '-' || value[13] != '-' || value[18] != '-' || value[23] != '-')
            {
                throw std::invalid_argument("Invalid GUID string format: " + value);
            }

            size_t offsets[16] = { 0, 2, 4, 6, 9, 11, 14, 16, 19, 21, 24, 26, 28, 30, 32, 34 };
            for (size_t i = 0; i < 16; i++)
            {
                parsed[i] = parseHexByte(value[offsets[i]], value[offsets[i] + 1]);
            }
            return GUID(parsed);
        }

        if (value.size() == 32)
        {
            for (size_t i = 0; i < 16; i++)
            {
                parsed[i] = parseHexByte(value[i * 2], value[i * 2 + 1]);
            }
            return GUID(parsed);
        }

        throw std::invalid_argument("Invalid GUID string length: " + value);
    }

    GUID GUID::fromBytes(const std::array<uint8_t, 16>& rawBytes)
    {
        return GUID(rawBytes);
    }

    GUID GUID::fromBytes(const std::vector<uint8_t>& rawBytes)
    {
        if (rawBytes.size() != 16)
        {
            throw std::invalid_argument("GUID requires exactly 16 bytes");
        }

        std::array<uint8_t, 16> fixedBytes{};
        for (size_t i = 0; i < 16; i++)
        {
            fixedBytes[i] = rawBytes[i];
        }
        return GUID(fixedBytes);
    }

    std::string GUID::toString() const
    {
        std::string result;
        result.reserve(36);
        for (size_t i = 0; i < 16; i++)
        {
            if (i == 4 || i == 6 || i == 8 || i == 10)
            {
                result.push_back('-');
            }
            uint8_t high = (bytes[i] >> 4) & 0x0F;
            uint8_t low  = bytes[i] & 0x0F;
            result.push_back(high < 10 ? static_cast<char>('0' + high) : static_cast<char>('a' + (high - 10)));
            result.push_back(low < 10 ? static_cast<char>('0' + low) : static_cast<char>('a' + (low - 10)));
        }
        return result;
    }

    const std::array<uint8_t, 16>& GUID::toBytes() const
    {
        return bytes;
    }

    std::vector<uint8_t> GUID::toByteVector() const
    {
        return std::vector<uint8_t>(bytes.begin(), bytes.end());
    }

    bool GUID::isEmpty() const
    {
        for (size_t i = 0; i < bytes.size(); i++)
        {
            if (bytes[i] != 0)
            {
                return false;
            }
        }
        return true;
    }

    bool GUID::operator==(const GUID& other) const
    {
        return bytes == other.bytes;
    }

    bool GUID::operator!=(const GUID& other) const
    {
        return bytes != other.bytes;
    }

    bool GUID::operator<(const GUID& other) const
    {
        return bytes < other.bytes;
    }

    uint8_t GUID::parseHexNibble(char ch)
    {
        if (ch >= '0' && ch <= '9')
        {
            return static_cast<uint8_t>(ch - '0');
        }
        if (ch >= 'a' && ch <= 'f')
        {
            return static_cast<uint8_t>(10 + (ch - 'a'));
        }
        if (ch >= 'A' && ch <= 'F')
        {
            return static_cast<uint8_t>(10 + (ch - 'A'));
        }
        throw std::invalid_argument("Invalid hex character in GUID");
    }

    uint8_t GUID::parseHexByte(char high, char low)
    {
        return static_cast<uint8_t>((parseHexNibble(high) << 4) | parseHexNibble(low));
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("GUID/DefaultAndEmptyState")
{
    CADacomb::GUID empty;
    CHECK(empty.isEmpty());
    CHECK(empty.toString() == "00000000-0000-0000-0000-000000000000");
    CHECK(CADacomb::GUID("") == empty);
    CHECK(CADacomb::GUID::fromString("00000000-0000-0000-0000-000000000000") == empty);

    std::array<uint8_t, 16> zeroBytes{};
    CHECK(empty.toBytes() == zeroBytes);
}

TEST_CASE("GUID/StringAndByteConversions")
{
    CADacomb::GUID fromLower = CADacomb::GUID::fromString("12345678-9abc-4def-8123-456789abcdef");
    CADacomb::GUID fromUpper("12345678-9ABC-4DEF-8123-456789ABCDEF");
    CADacomb::GUID fromCompact = CADacomb::GUID::fromString("123456789abcdef08123456789abcdef");
    CADacomb::GUID fromNoDash("123456789abc4def8123456789abcdef");

    CHECK_FALSE(fromLower.isEmpty());
    CHECK(fromLower == fromUpper);
    CHECK(fromLower == fromNoDash);
    CHECK(fromLower.toString() == "12345678-9abc-4def-8123-456789abcdef");
    CHECK(fromCompact.toBytes()[7] == 0xF0);

    std::array<uint8_t, 16> expectedBytes = { 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0x4D, 0xEF, 0x81, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF };
    CHECK(fromLower.toBytes() == expectedBytes);
    CHECK(CADacomb::GUID::fromBytes(expectedBytes) == fromLower);

    std::vector<uint8_t> vecBytes = fromLower.toByteVector();
    CHECK(vecBytes.size() == 16);
    CHECK(CADacomb::GUID::fromBytes(vecBytes) == fromLower);

    CHECK_THROWS_AS(CADacomb::GUID::fromString("invalid"), std::invalid_argument);
    CHECK_THROWS_AS(CADacomb::GUID::fromString("12345678-1234-4234-8234-123456789abz"), std::invalid_argument);
    CHECK_THROWS_AS(CADacomb::GUID::fromString("12345678_1234-4234-8234-123456789abc"), std::invalid_argument);
    CHECK_THROWS_AS(CADacomb::GUID::fromBytes(std::vector<uint8_t>{ 1, 2, 3 }), std::invalid_argument);
}

TEST_CASE("GUID/EqualityAndComparison")
{
    CADacomb::GUID g1("00000000-0000-4000-8000-000000000001");
    CADacomb::GUID g2("00000000-0000-4000-8000-000000000001");
    CADacomb::GUID g3("00000000-0000-4000-8000-000000000002");

    CHECK(g1 == g2);
    CHECK(g1 != g3);
    CHECK(g1 < g3);
}

TEST_CASE("GUID/RandomGeneration")
{
    CADacomb::GUID g1 = CADacomb::GUID::random();
    CADacomb::GUID g2 = CADacomb::GUID::random();

    CHECK_FALSE(g1.isEmpty());
    CHECK_FALSE(g2.isEmpty());
    CHECK(g1.toString().length() == 36);
    CHECK(g2.toString().length() == 36);
    CHECK((g1.toBytes()[6] & 0xF0) == 0x40);
    CHECK((g1.toBytes()[8] & 0xC0) == 0x80);
    CHECK(g1 != g2);
}

#include "CADacomb/Core/Util/RandomScope.h"

TEST_CASE("GUID/DeterministicInsideRandomScope")
{
    CADacomb::GUID a1;
    CADacomb::GUID a2;
    {
        CADacomb::RandomScope scope(1337ULL);
        a1 = CADacomb::GUID::random();
        a2 = CADacomb::GUID::random();
    }

    CADacomb::GUID b1;
    CADacomb::GUID b2;
    {
        CADacomb::RandomScope scope(1337ULL);
        b1 = CADacomb::GUID::random();
        b2 = CADacomb::GUID::random();
    }

    CHECK(a1 == b1);
    CHECK(a2 == b2);
    CHECK(a1 != a2);
    CHECK((a1.toBytes()[6] & 0xF0) == 0x40);
    CHECK((a1.toBytes()[8] & 0xC0) == 0x80);
}
#endif
