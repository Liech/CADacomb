#include "CADacomb/Core/Util/Compression/MinizCompression.h"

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

    std::vector<uint8_t> MinizCompression::compress(const std::map<std::string, std::vector<uint8_t>>& entries) const
    {
        mz_zip_archive zip;
        std::memset(&zip, 0, sizeof(zip));
        if (!mz_zip_writer_init_heap(&zip, 0, 0))
        {
            throw std::runtime_error("Failed to initialize miniz ZIP writer");
        }

        uint8_t emptyByte = 0;
        for (const auto& entry : entries)
        {
            const uint8_t* dataPtr = entry.second.empty() ? &emptyByte : entry.second.data();
            if (!mz_zip_writer_add_mem(&zip, entry.first.c_str(), dataPtr, entry.second.size(), static_cast<mz_uint>(compressionLevel)))
            {
                mz_zip_writer_end(&zip);
                throw std::runtime_error("Failed to add entry to miniz ZIP archive: " + entry.first);
            }
        }

        void*  archiveBuffer = nullptr;
        size_t archiveSize   = 0;
        if (!mz_zip_writer_finalize_heap_archive(&zip, &archiveBuffer, &archiveSize))
        {
            mz_zip_writer_end(&zip);
            throw std::runtime_error("Failed to finalize miniz ZIP archive");
        }

        std::vector<uint8_t> result(archiveSize);
        if (archiveSize > 0)
        {
            std::memcpy(result.data(), archiveBuffer, archiveSize);
        }
        mz_free(archiveBuffer);
        mz_zip_writer_end(&zip);
        return result;
    }

    std::map<std::string, std::vector<uint8_t>> MinizCompression::decompress(const std::vector<uint8_t>& archiveData) const
    {
        if (archiveData.empty())
        {
            throw std::runtime_error("Cannot decompress empty ZIP archive");
        }

        mz_zip_archive zip;
        std::memset(&zip, 0, sizeof(zip));
        if (!mz_zip_reader_init_mem(&zip, archiveData.data(), archiveData.size(), 0))
        {
            throw std::runtime_error("Failed to open miniz ZIP archive");
        }

        std::map<std::string, std::vector<uint8_t>> entries;
        mz_uint                                     fileCount = mz_zip_reader_get_num_files(&zip);
        for (mz_uint i = 0; i < fileCount; i++)
        {
            if (mz_zip_reader_is_file_a_directory(&zip, i))
            {
                continue;
            }

            mz_zip_archive_file_stat stat;
            if (!mz_zip_reader_file_stat(&zip, i, &stat))
            {
                mz_zip_reader_end(&zip);
                throw std::runtime_error("Failed to stat entry in miniz ZIP archive");
            }

            size_t extractedSize = 0;
            void*  extracted     = mz_zip_reader_extract_to_heap(&zip, i, &extractedSize, 0);
            if (extracted == nullptr)
            {
                mz_zip_reader_end(&zip);
                throw std::runtime_error("Failed to extract entry from miniz ZIP archive: " + std::string(stat.m_filename));
            }

            std::vector<uint8_t> data(extractedSize);
            if (extractedSize > 0)
            {
                std::memcpy(data.data(), extracted, extractedSize);
            }
            mz_free(extracted);
            entries[std::string(stat.m_filename)] = std::move(data);
        }

        mz_zip_reader_end(&zip);
        return entries;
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
    CADacomb::MinizCompression                  compression;
    std::map<std::string, std::vector<uint8_t>> input;
    input["project.json"] = { '{', '}' };
    input["data/a.bin"]   = std::vector<uint8_t>(4096, 0x42);
    input["empty.bin"]    = {};

    std::vector<uint8_t> zipBytes = compression.compress(input);
    REQUIRE(zipBytes.size() >= 4);
    CHECK(zipBytes[0] == 'P');
    CHECK(zipBytes[1] == 'K');
    CHECK(zipBytes.size() < input["data/a.bin"].size());

    std::map<std::string, std::vector<uint8_t>> restored = compression.decompress(zipBytes);
    CHECK(restored.size() == 3);
    CHECK(restored["project.json"] == input["project.json"]);
    CHECK(restored["data/a.bin"] == input["data/a.bin"]);
    CHECK(restored["empty.bin"].empty());
}

TEST_CASE("MinizCompression/EmptyArchiveRoundTrip")
{
    CADacomb::MinizCompression                  compression;
    std::map<std::string, std::vector<uint8_t>> empty;

    std::vector<uint8_t>                        zipBytes = compression.compress(empty);
    std::map<std::string, std::vector<uint8_t>> restored = compression.decompress(zipBytes);
    CHECK(restored.empty());
}

TEST_CASE("MinizCompression/CompressionLevelsAndInterfacePolymorphism")
{
    CADacomb::MinizCompression miniz(99);
    CHECK(miniz.getCompressionLevel() == 10);

    miniz.setCompressionLevel(-5);
    CHECK(miniz.getCompressionLevel() == 0);

    miniz.setCompressionLevel(9);
    CHECK(miniz.getCompressionLevel() == 9);

    const CADacomb::Compression&                iface = miniz;
    std::map<std::string, std::vector<uint8_t>> input;
    std::vector<uint8_t>                        payload;
    payload.reserve(1024);
    for (size_t i = 0; i < 1024; i++)
    {
        payload.push_back(static_cast<uint8_t>(i % 17));
    }
    input["pattern.bin"] = payload;

    std::vector<uint8_t>                        compressed = iface.compress(input);
    std::map<std::string, std::vector<uint8_t>> restored   = iface.decompress(compressed);
    CHECK(restored["pattern.bin"] == payload);
}

TEST_CASE("MinizCompression/InvalidCompressedDataThrows")
{
    CADacomb::MinizCompression compression;
    std::vector<uint8_t>       corrupt = { 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02 };

    CHECK_THROWS_AS(compression.decompress(corrupt), std::runtime_error);
}
#endif
