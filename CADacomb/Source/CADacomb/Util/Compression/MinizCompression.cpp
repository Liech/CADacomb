#include "CADacomb/Util/Compression/MinizCompression.h"

#include <algorithm>
#include <cstring>
#include <miniz/miniz.h>
#include <stdexcept>

namespace CADacomb
{
    MinizCompression::MinizCompression() {}

    MinizCompression::MinizCompression(int level)
    {
        setCompressionLevel(level);
    }

    MinizCompression::~MinizCompression() {}

    std::vector<uint8_t> MinizCompression::compress(const std::vector<uint8_t>& data) const
    {
        if (data.empty())
        {
            return {};
        }

        mz_ulong             sourceLength = static_cast<mz_ulong>(data.size());
        mz_ulong             destLength   = mz_compressBound(sourceLength);
        std::vector<uint8_t> compressed(static_cast<size_t>(destLength));

        int status = mz_compress2(compressed.data(), &destLength, data.data(), sourceLength, compressionLevel);
        if (status != MZ_OK)
        {
            throw std::runtime_error("Failed to compress data with miniz");
        }

        compressed.resize(static_cast<size_t>(destLength));
        return compressed;
    }

    std::vector<uint8_t> MinizCompression::decompress(const std::vector<uint8_t>& compressedData) const
    {
        if (compressedData.empty())
        {
            return {};
        }

        size_t outLength    = 0;
        void*  decompressed = tinfl_decompress_mem_to_heap(compressedData.data(), compressedData.size(), &outLength, TINFL_FLAG_PARSE_ZLIB_HEADER);
        if (decompressed == nullptr)
        {
            throw std::runtime_error("Failed to decompress data with miniz");
        }

        std::vector<uint8_t> result(outLength);
        if (outLength > 0)
        {
            std::memcpy(result.data(), decompressed, outLength);
        }
        mz_free(decompressed);
        return result;
    }

    int MinizCompression::getCompressionLevel() const
    {
        return compressionLevel;
    }

    void MinizCompression::setCompressionLevel(int level)
    {
        compressionLevel = std::clamp(level, static_cast<int>(MZ_NO_COMPRESSION), static_cast<int>(MZ_UBER_COMPRESSION));
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("MinizCompression/RoundTripRepetitiveData")
{
    CADacomb::MinizCompression compression;
    std::vector<uint8_t>       original(4096, 0x42);

    std::vector<uint8_t> compressed = compression.compress(original);
    CHECK_FALSE(compressed.empty());
    CHECK(compressed.size() < original.size());

    std::vector<uint8_t> restored = compression.decompress(compressed);
    CHECK(restored == original);
}

TEST_CASE("MinizCompression/EmptyBufferRoundTrip")
{
    CADacomb::MinizCompression compression;
    std::vector<uint8_t>       empty;

    CHECK(compression.compress(empty).empty());
    CHECK(compression.decompress(empty).empty());
}

TEST_CASE("MinizCompression/CompressionLevelsAndInterfacePolymorphism")
{
    CADacomb::MinizCompression miniz(99);
    CHECK(miniz.getCompressionLevel() == 10);

    miniz.setCompressionLevel(-5);
    CHECK(miniz.getCompressionLevel() == 0);

    miniz.setCompressionLevel(9);
    CHECK(miniz.getCompressionLevel() == 9);

    const CADacomb::Compression& iface = miniz;
    std::vector<uint8_t>         original;
    original.reserve(1024);
    for (size_t i = 0; i < 1024; i++)
    {
        original.push_back(static_cast<uint8_t>(i % 17));
    }

    std::vector<uint8_t> compressed = iface.compress(original);
    std::vector<uint8_t> restored   = iface.decompress(compressed);
    CHECK(restored == original);
}

TEST_CASE("MinizCompression/InvalidCompressedDataThrows")
{
    CADacomb::MinizCompression compression;
    std::vector<uint8_t>       corrupt = { 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02 };

    CHECK_THROWS_AS(compression.decompress(corrupt), std::runtime_error);
}
#endif
