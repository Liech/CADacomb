#include "CADacomb/Scene/Storage/ZipResourceStore.h"

#include "CADacomb/Util/Compression/MinizCompression.h"

#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace CADacomb::Scene
{
    ZipResourceStore::ZipResourceStore()
      : compression(std::make_unique<MinizCompression>())
    {
    }

    ZipResourceStore::~ZipResourceStore() {}

    std::string ZipResourceStore::write(const std::string& key, const std::vector<uint8_t>& data)
    {
        entries[key] = data;
        return key;
    }

    std::vector<uint8_t> ZipResourceStore::read(const std::string& key) const
    {
        auto it = entries.find(key);
        if (it == entries.end())
        {
            throw std::runtime_error("Resource key not found in ZipResourceStore: " + key);
        }
        return it->second;
    }

    bool ZipResourceStore::exists(const std::string& key) const
    {
        return entries.find(key) != entries.end();
    }

    bool ZipResourceStore::remove(const std::string& key)
    {
        return entries.erase(key) > 0;
    }

    std::vector<uint8_t> ZipResourceStore::toBytes() const
    {
        return compression->compress(entries);
    }

    void ZipResourceStore::fromBytes(const std::vector<uint8_t>& bytes)
    {
        entries = compression->decompress(bytes);
    }

    void ZipResourceStore::saveToFile(const std::string& filePath) const
    {
        std::filesystem::path targetPath(filePath);
        if (targetPath.has_parent_path())
        {
            std::filesystem::create_directories(targetPath.parent_path());
        }

        std::ofstream stream(targetPath, std::ios::binary | std::ios::trunc);
        if (!stream.is_open())
        {
            throw std::runtime_error("Failed to open archive for writing: " + filePath);
        }

        std::vector<uint8_t> bytes = toBytes();
        if (!bytes.empty())
        {
            std::vector<char> buffer(bytes.size());
            for (size_t i = 0; i < bytes.size(); i++)
            {
                buffer[i] = static_cast<char>(bytes[i]);
            }
            stream.write(buffer.data(), static_cast<std::streamsize>(buffer.size()));
            if (!stream.good())
            {
                throw std::runtime_error("Failed to write archive: " + filePath);
            }
        }
    }

    void ZipResourceStore::loadFromFile(const std::string& filePath)
    {
        std::ifstream stream(std::filesystem::path(filePath), std::ios::binary | std::ios::ate);
        if (!stream.is_open())
        {
            throw std::runtime_error("Failed to open archive for reading: " + filePath);
        }

        std::streamsize size = stream.tellg();
        if (size < 0)
        {
            throw std::runtime_error("Failed to determine archive size: " + filePath);
        }

        std::vector<uint8_t> bytes(static_cast<size_t>(size));
        if (size > 0)
        {
            stream.seekg(0, std::ios::beg);
            std::vector<char> buffer(static_cast<size_t>(size));
            stream.read(buffer.data(), size);
            if (!stream.good())
            {
                throw std::runtime_error("Failed to read archive: " + filePath);
            }
            for (size_t i = 0; i < bytes.size(); i++)
            {
                bytes[i] = static_cast<uint8_t>(buffer[i]);
            }
        }

        fromBytes(bytes);
    }

    void ZipResourceStore::clear()
    {
        entries.clear();
    }

    size_t ZipResourceStore::getEntryCount() const
    {
        return entries.size();
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Util/GUID.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("ZipResourceStore/MemoryRoundTripAndCompression")
{
    CADacomb::Scene::ZipResourceStore store;
    std::vector<uint8_t>              payload1(2048, 0x33);
    std::vector<uint8_t>              payload2 = { 0x01, 0x02, 0x03, 0xFF };
    std::vector<uint8_t>              emptyPayload;

    CHECK(store.write("a.bin", payload1) == "a.bin");
    CHECK(store.write("nested/b.bin", payload2) == "nested/b.bin");
    CHECK(store.write("empty.bin", emptyPayload) == "empty.bin");
    CHECK(store.getEntryCount() == 3);
    CHECK(store.exists("a.bin"));
    CHECK_FALSE(store.exists("missing.bin"));

    std::vector<uint8_t> archiveBytes = store.toBytes();
    REQUIRE(archiveBytes.size() >= 4);
    CHECK(archiveBytes[0] == 'P');
    CHECK(archiveBytes[1] == 'K');
    CHECK(archiveBytes.size() < payload1.size());

    CADacomb::Scene::ZipResourceStore restored;
    restored.fromBytes(archiveBytes);
    CHECK(restored.getEntryCount() == 3);
    CHECK(restored.read("a.bin") == payload1);
    CHECK(restored.read("nested/b.bin") == payload2);
    CHECK(restored.read("empty.bin").empty());

    CHECK(restored.remove("a.bin"));
    CHECK_FALSE(restored.exists("a.bin"));
    CHECK_FALSE(restored.remove("a.bin"));
    CHECK_THROWS_AS(restored.read("a.bin"), std::runtime_error);
}

TEST_CASE("ZipResourceStore/FileRoundTripAndInvalidData")
{
    std::filesystem::path             tempFile = std::filesystem::temp_directory_path() / ("cadacomb_zip_" + CADacomb::GUID::random().toString() + ".zip.cadaver");
    CADacomb::Scene::ZipResourceStore store;
    std::vector<uint8_t>              payload = { 0x10, 0x20, 0x30, 0x40, 0x50 };
    store.write("project.json", payload);
    store.saveToFile(tempFile.string());

    CADacomb::Scene::ZipResourceStore loaded;
    loaded.loadFromFile(tempFile.string());
    CHECK(loaded.read("project.json") == payload);

    std::filesystem::remove(tempFile);

    CADacomb::Scene::ZipResourceStore invalid;
    CHECK_THROWS_AS(invalid.fromBytes({ 0x00, 0x01, 0x02 }), std::runtime_error);
}
#endif
