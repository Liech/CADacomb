#include "MemoryResourceStore.h"

#include <stdexcept>

namespace CADacomb::Scene
{
    MemoryResourceStore::MemoryResourceStore() {}

    MemoryResourceStore::~MemoryResourceStore() {}

    std::string MemoryResourceStore::write(const std::string& key, const std::vector<uint8_t>& data)
    {
        resources[key] = data;
        return key;
    }

    std::vector<uint8_t> MemoryResourceStore::read(const std::string& key) const
    {
        std::unordered_map<std::string, std::vector<uint8_t>>::const_iterator it = resources.find(key);
        if (it == resources.end())
        {
            throw std::out_of_range("Resource not found: " + key);
        }

        return it->second;
    }

    bool MemoryResourceStore::exists(const std::string& key) const
    {
        return resources.find(key) != resources.end();
    }

    bool MemoryResourceStore::remove(const std::string& key)
    {
        return resources.erase(key) > 0;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("MemoryResourceStore/WriteReadOverwriteExistsRemove")
{
    CADacomb::Scene::MemoryResourceStore store;
    std::string                          key      = "mesh.step";
    std::vector<uint8_t>                 payload1 = { 0x01, 0x02, 0x03, 0xFF };
    std::vector<uint8_t>                 payload2 = { 0x0A, 0x0B };

    CHECK_FALSE(store.exists(key));
    CHECK_THROWS_AS(store.read(key), std::out_of_range);

    CHECK(store.write(key, payload1) == key);
    CHECK(store.exists(key));
    CHECK(store.read(key) == payload1);

    CHECK(store.write(key, payload2) == key);
    CHECK(store.read(key) == payload2);

    CHECK(store.remove(key));
    CHECK_FALSE(store.exists(key));
    CHECK_FALSE(store.remove(key));
    CHECK_THROWS_AS(store.read(key), std::out_of_range);
}
#endif
