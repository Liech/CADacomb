#include "DirectoryResourceStore.h"

#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace CADacomb::Scene
{
    DirectoryResourceStore::DirectoryResourceStore() {}

    DirectoryResourceStore::~DirectoryResourceStore() {}

    std::string DirectoryResourceStore::write(const std::string& key, const std::vector<uint8_t>& data)
    {
        std::filesystem::path filePath = std::filesystem::path(rootDirectory) / std::filesystem::path(key);
        if (filePath.has_parent_path())
        {
            std::filesystem::create_directories(filePath.parent_path());
        }

        std::ofstream stream(filePath, std::ios::binary | std::ios::trunc);
        if (!stream.is_open())
        {
            throw std::runtime_error("Failed to open resource file for writing: " + filePath.string());
        }

        if (!data.empty())
        {
            std::vector<char> buffer(data.size());
            for (size_t i = 0; i < data.size(); i++)
            {
                buffer[i] = static_cast<char>(data[i]);
            }
            stream.write(buffer.data(), static_cast<std::streamsize>(buffer.size()));
            if (!stream.good())
            {
                throw std::runtime_error("Failed to write resource file: " + filePath.string());
            }
        }

        return key;
    }

    std::vector<uint8_t> DirectoryResourceStore::read(const std::string& key) const
    {
        std::filesystem::path filePath = std::filesystem::path(rootDirectory) / std::filesystem::path(key);
        std::ifstream         stream(filePath, std::ios::binary | std::ios::ate);
        if (!stream.is_open())
        {
            throw std::runtime_error("Failed to open resource file for reading: " + filePath.string());
        }

        std::streamsize size = stream.tellg();
        if (size < 0)
        {
            throw std::runtime_error("Failed to determine resource file size: " + filePath.string());
        }

        std::vector<uint8_t> data(static_cast<size_t>(size));
        if (size > 0)
        {
            stream.seekg(0, std::ios::beg);
            std::vector<char> buffer(static_cast<size_t>(size));
            stream.read(buffer.data(), size);
            if (!stream.good())
            {
                throw std::runtime_error("Failed to read resource file: " + filePath.string());
            }

            for (size_t i = 0; i < data.size(); i++)
            {
                data[i] = static_cast<uint8_t>(buffer[i]);
            }
        }

        return data;
    }

    bool DirectoryResourceStore::exists(const std::string& key) const
    {
        std::filesystem::path filePath = std::filesystem::path(rootDirectory) / std::filesystem::path(key);
        return std::filesystem::is_regular_file(filePath);
    }

    bool DirectoryResourceStore::remove(const std::string& key)
    {
        std::filesystem::path filePath = std::filesystem::path(rootDirectory) / std::filesystem::path(key);
        return std::filesystem::remove(filePath);
    }

    void DirectoryResourceStore::setRootDirectory(const std::string& rootDirectory)
    {
        this->rootDirectory = rootDirectory;
    }

    const std::string& DirectoryResourceStore::getRootDirectory() const
    {
        return rootDirectory;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Util/GUID.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("DirectoryResourceStore/BinaryRoundTripNestedKeyOverwriteAndRemove")
{
    std::filesystem::path                   tempDir = std::filesystem::temp_directory_path() / ("cadacomb_store_" + CADacomb::GUID::random().toString());
    CADacomb::Scene::DirectoryResourceStore store;
    store.setRootDirectory(tempDir.string());
    CHECK(store.getRootDirectory() == tempDir.string());

    std::string          key      = "assets/test.bin";
    std::vector<uint8_t> payload1 = { 0x00, 0x01, 0x7F, 0x80, 0xFE, 0xFF };
    std::vector<uint8_t> payload2 = { 0x42, 0x43 };

    CHECK_FALSE(store.exists(key));
    CHECK_THROWS_AS(store.read(key), std::runtime_error);

    CHECK(store.write(key, payload1) == key);
    CHECK(store.exists(key));
    CHECK(std::filesystem::is_regular_file(tempDir / "assets" / "test.bin"));
    CHECK(store.read(key) == payload1);

    CHECK(store.write(key, payload2) == key);
    CHECK(store.read(key) == payload2);

    CHECK(store.remove(key));
    CHECK_FALSE(store.exists(key));
    CHECK_FALSE(store.remove(key));
    CHECK_THROWS_AS(store.read(key), std::runtime_error);

    std::filesystem::remove_all(tempDir);
}
#endif
