#include "CADacomb/Geometry/Volume/MagicaVox/VoxIO.h"

#include "CADacomb/Geometry/Volume/MergeStrategy/MostPrevalentExceptMergeStrategy.h"
#include "CADacomb/Math/Interpolation/ColorTable.h"
#include "CADacomb/Geometry/Volume/MagicaVox/VoxSceneData.h"

#define OGT_VOX_IMPLEMENTATION
#include <ogt_vox.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <glm/glm.hpp>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>

namespace CADacomb
{
    VoxIO::VoxIO() {}

    VoxIO::~VoxIO() {}

    uint32_t VoxIO::nextPowerOfTwo(uint32_t value)
    {
        uint32_t pot = 1u;
        while (pot < value)
        {
            pot <<= 1u;
        }
        return pot;
    }

    VoxSceneData VoxIO::loadFromBytes(const std::vector<uint8_t>& bytes)
    {
        VoxSceneData result;
        if (bytes.empty())
        {
            return result;
        }

        const ogt_vox_scene* scene = ogt_vox_read_scene(bytes.data(), static_cast<uint32_t>(bytes.size()));
        if (!scene)
        {
            return result;
        }

        std::vector<Interpolation::Color> paletteColors(256, Interpolation::Color(0.0f, 0.0f, 0.0f, 0.0f));
        for (uint32_t i = 1u; i < 256u; i++)
        {
            const ogt_vox_rgba& c = scene->palette.color[i];
            paletteColors[i] = Interpolation::Color::fromSRGB(static_cast<float>(c.r) / 255.0f, static_cast<float>(c.g) / 255.0f, static_cast<float>(c.b) / 255.0f, static_cast<float>(c.a) / 255.0f);
        }
        result.colorTable.setColors(paletteColors);

        std::vector<glm::ivec3> placedCoords;
        std::vector<uint8_t>    placedColors;
        glm::ivec3              minCoord(std::numeric_limits<int>::max());
        glm::ivec3              maxCoord(std::numeric_limits<int>::lowest());

        for (uint32_t instIdx = 0u; instIdx < scene->num_instances; instIdx++)
        {
            const ogt_vox_instance& inst = scene->instances[instIdx];
            if (inst.hidden || inst.model_index >= scene->num_models)
            {
                continue;
            }
            if (inst.layer_index < scene->num_layers && scene->layers[inst.layer_index].hidden)
            {
                continue;
            }

            const ogt_vox_model* model = scene->models[inst.model_index];
            if (!model || !model->voxel_data)
            {
                continue;
            }

            ogt_vox_transform worldTransform = inst.transform;
            uint32_t          groupIdx       = inst.group_index;
            bool              groupHidden    = false;
            while (groupIdx != k_invalid_group_index && groupIdx < scene->num_groups)
            {
                const ogt_vox_group& group = scene->groups[groupIdx];
                if (group.hidden)
                {
                    groupHidden = true;
                    break;
                }
                worldTransform = ogt_vox_transform_multiply(worldTransform, group.transform);
                groupIdx       = group.parent_group_index;
            }
            if (groupHidden)
            {
                continue;
            }

            float halfX = std::floor(static_cast<float>(model->size_x) * 0.5f);
            float halfY = std::floor(static_cast<float>(model->size_y) * 0.5f);
            float halfZ = std::floor(static_cast<float>(model->size_z) * 0.5f);

            for (uint32_t z = 0u; z < model->size_z; z++)
            {
                for (uint32_t y = 0u; y < model->size_y; y++)
                {
                    for (uint32_t x = 0u; x < model->size_x; x++)
                    {
                        uint8_t colorIndex = model->voxel_data[x + y * model->size_x + z * model->size_x * model->size_y];
                        if (colorIndex == 0u)
                        {
                            continue;
                        }

                        float lx = static_cast<float>(x) - halfX;
                        float ly = static_cast<float>(y) - halfY;
                        float lz = static_cast<float>(z) - halfZ;

                        float wx = lx * worldTransform.m00 + ly * worldTransform.m10 + lz * worldTransform.m20 + worldTransform.m30;
                        float wy = lx * worldTransform.m01 + ly * worldTransform.m11 + lz * worldTransform.m21 + worldTransform.m31;
                        float wz = lx * worldTransform.m02 + ly * worldTransform.m12 + lz * worldTransform.m22 + worldTransform.m32;

                        // Convert MagicaVoxel Z-up (wx, wy, wz) to Y-up (wx, wz, wy).
                        glm::ivec3 coord(static_cast<int>(std::floor(wx)), static_cast<int>(std::floor(wz)), static_cast<int>(std::floor(wy)));
                        minCoord = glm::min(minCoord, coord);
                        maxCoord = glm::max(maxCoord, coord);
                        placedCoords.push_back(coord);
                        placedColors.push_back(colorIndex);
                    }
                }
            }
        }

        ogt_vox_destroy_scene(scene);

        if (placedCoords.empty())
        {
            return result;
        }

        glm::ivec3 extent    = (maxCoord - minCoord) + glm::ivec3(1);
        uint32_t   maxExtent = static_cast<uint32_t>(std::max({ extent.x, extent.y, extent.z, 1 }));
        uint32_t   dimension = nextPowerOfTwo(maxExtent);

        auto svo = std::make_unique<SVO<uint8_t>>(dimension, static_cast<uint8_t>(0), MostPrevalentExceptMergeStrategy<uint8_t, 0>::instance());
        for (size_t i = 0; i < placedCoords.size(); i++)
        {
            svo->setVoxel(placedCoords[i] - minCoord, placedColors[i]);
        }

        result.svo  = std::move(svo);
        result.aabb = AABB3(glm::dvec3(0.0), glm::dvec3(static_cast<double>(dimension)));
        return result;
    }

    VoxSceneData VoxIO::loadFromFile(const std::string& filePath)
    {
        std::ifstream input(filePath, std::ios::binary);
        if (!input.is_open())
        {
            throw std::runtime_error("Could not open VOX file for reading: " + filePath);
        }
        std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
        return loadFromBytes(bytes);
    }

    std::vector<uint8_t> VoxIO::saveToBytes(const SVO<uint8_t>& svo, const Interpolation::ColorTable& colorTable)
    {
        glm::ivec3 minCoord(std::numeric_limits<int>::max());
        glm::ivec3 maxCoord(std::numeric_limits<int>::lowest());
        bool       hasSolid = false;

        svo.traverseLeaves(
          [&](const SVONode<uint8_t>& node, const glm::ivec3& offset, uint32_t nodeDim, int)
          {
              if (node.value == 0u)
              {
                  return;
              }
              hasSolid = true;
              minCoord = glm::min(minCoord, offset);
              maxCoord = glm::max(maxCoord, offset + glm::ivec3(static_cast<int>(nodeDim) - 1));
          });

        if (!hasSolid)
        {
            return {};
        }

        const int kTileSize = 256;

        std::map<std::tuple<int, int, int>, size_t> tileIndices;
        std::vector<glm::ivec3>                     tileMins;
        std::vector<glm::ivec3>                     tileMaxs;

        // Pass 2: compute tight Z-up bounding box per 256^3 tile.
        svo.traverseLeaves(
          [&](const SVONode<uint8_t>& node, const glm::ivec3& offset, uint32_t nodeDim, int)
          {
              if (node.value == 0u)
              {
                  return;
              }
              glm::ivec3 relMin = offset - minCoord;
              glm::ivec3 relMax = (offset + glm::ivec3(static_cast<int>(nodeDim) - 1)) - minCoord;

              // Convert Y-up (x, y, z) to MagicaVoxel Z-up (x, z, y).
              glm::ivec3 zMin(relMin.x, relMin.z, relMin.y);
              glm::ivec3 zMax(relMax.x, relMax.z, relMax.y);

              int txMin = zMin.x / kTileSize;
              int txMax = zMax.x / kTileSize;
              int tyMin = zMin.y / kTileSize;
              int tyMax = zMax.y / kTileSize;
              int tzMin = zMin.z / kTileSize;
              int tzMax = zMax.z / kTileSize;

              for (int tz = tzMin; tz <= tzMax; tz++)
              {
                  int czMin = std::max(zMin.z, tz * kTileSize);
                  int czMax = std::min(zMax.z, (tz + 1) * kTileSize - 1);
                  for (int ty = tyMin; ty <= tyMax; ty++)
                  {
                      int cyMin = std::max(zMin.y, ty * kTileSize);
                      int cyMax = std::min(zMax.y, (ty + 1) * kTileSize - 1);
                      for (int tx = txMin; tx <= txMax; tx++)
                      {
                          int cxMin = std::max(zMin.x, tx * kTileSize);
                          int cxMax = std::min(zMax.x, (tx + 1) * kTileSize - 1);

                          glm::ivec3                clampedMin(cxMin, cyMin, czMin);
                          glm::ivec3                clampedMax(cxMax, cyMax, czMax);
                          std::tuple<int, int, int> key(tx, ty, tz);
                          auto                      it = tileIndices.find(key);
                          if (it == tileIndices.end())
                          {
                              size_t idx       = tileMins.size();
                              tileIndices[key] = idx;
                              tileMins.push_back(clampedMin);
                              tileMaxs.push_back(clampedMax);
                          }
                          else
                          {
                              tileMins[it->second] = glm::min(tileMins[it->second], clampedMin);
                              tileMaxs[it->second] = glm::max(tileMaxs[it->second], clampedMax);
                          }
                      }
                  }
              }
          });

        size_t                            tileCount = tileMins.size();
        std::vector<std::vector<uint8_t>> tileVoxels(tileCount);
        std::vector<glm::uvec3>           tileSizes(tileCount);
        for (size_t i = 0; i < tileCount; i++)
        {
            glm::ivec3 extent = (tileMaxs[i] - tileMins[i]) + glm::ivec3(1);
            tileSizes[i]      = glm::uvec3(static_cast<uint32_t>(extent.x), static_cast<uint32_t>(extent.y), static_cast<uint32_t>(extent.z));
            tileVoxels[i].assign(static_cast<size_t>(tileSizes[i].x) * static_cast<size_t>(tileSizes[i].y) * static_cast<size_t>(tileSizes[i].z), 0u);
        }

        // Pass 3: fill voxel data per tile.
        svo.traverseLeaves(
          [&](const SVONode<uint8_t>& node, const glm::ivec3& offset, uint32_t nodeDim, int)
          {
              if (node.value == 0u)
              {
                  return;
              }
              glm::ivec3 relMin = offset - minCoord;
              glm::ivec3 relMax = (offset + glm::ivec3(static_cast<int>(nodeDim) - 1)) - minCoord;

              glm::ivec3 zMin(relMin.x, relMin.z, relMin.y);
              glm::ivec3 zMax(relMax.x, relMax.z, relMax.y);

              int txMin = zMin.x / kTileSize;
              int txMax = zMax.x / kTileSize;
              int tyMin = zMin.y / kTileSize;
              int tyMax = zMax.y / kTileSize;
              int tzMin = zMin.z / kTileSize;
              int tzMax = zMax.z / kTileSize;

              for (int tz = tzMin; tz <= tzMax; tz++)
              {
                  int czMin = std::max(zMin.z, tz * kTileSize);
                  int czMax = std::min(zMax.z, (tz + 1) * kTileSize - 1);
                  for (int ty = tyMin; ty <= tyMax; ty++)
                  {
                      int cyMin = std::max(zMin.y, ty * kTileSize);
                      int cyMax = std::min(zMax.y, (ty + 1) * kTileSize - 1);
                      for (int tx = txMin; tx <= txMax; tx++)
                      {
                          int cxMin = std::max(zMin.x, tx * kTileSize);
                          int cxMax = std::min(zMax.x, (tx + 1) * kTileSize - 1);

                          size_t                tileIdx = tileIndices[std::tuple<int, int, int>(tx, ty, tz)];
                          const glm::ivec3&     tMin    = tileMins[tileIdx];
                          const glm::uvec3&     tSize   = tileSizes[tileIdx];
                          std::vector<uint8_t>& grid    = tileVoxels[tileIdx];
                          size_t                spanX   = static_cast<size_t>(cxMax - cxMin + 1);
                          size_t                localX0 = static_cast<size_t>(cxMin - tMin.x);
                          size_t                strideY = static_cast<size_t>(tSize.x);
                          size_t                strideZ = static_cast<size_t>(tSize.x) * static_cast<size_t>(tSize.y);

                          for (int vz = czMin; vz <= czMax; vz++)
                          {
                              size_t zOff = static_cast<size_t>(vz - tMin.z) * strideZ;
                              for (int vy = cyMin; vy <= cyMax; vy++)
                              {
                                  size_t rowOff = zOff + static_cast<size_t>(vy - tMin.y) * strideY + localX0;
                                  std::fill_n(grid.data() + rowOff, spanX, node.value);
                              }
                          }
                      }
                  }
              }
          });

        std::vector<ogt_vox_model>        models(tileCount);
        std::vector<const ogt_vox_model*> modelPtrs(tileCount);
        std::vector<ogt_vox_instance>     instances(tileCount);
        std::vector<std::string>          instanceNames(tileCount);

        for (size_t i = 0; i < tileCount; i++)
        {
            models[i]            = {};
            models[i].size_x     = tileSizes[i].x;
            models[i].size_y     = tileSizes[i].y;
            models[i].size_z     = tileSizes[i].z;
            models[i].voxel_data = tileVoxels[i].data();
            modelPtrs[i]         = &models[i];

            instanceNames[i]           = "Tile_" + std::to_string(i);
            instances[i]               = {};
            instances[i].name          = instanceNames[i].c_str();
            instances[i].transform     = ogt_vox_transform_get_identity();
            instances[i].transform.m30 = static_cast<float>(tileMins[i].x + static_cast<int>(tileSizes[i].x / 2u));
            instances[i].transform.m31 = static_cast<float>(tileMins[i].y + static_cast<int>(tileSizes[i].y / 2u));
            instances[i].transform.m32 = static_cast<float>(tileMins[i].z + static_cast<int>(tileSizes[i].z / 2u));
            instances[i].model_index   = static_cast<uint32_t>(i);
            instances[i].layer_index   = 0u;
            instances[i].group_index   = 0u;
            instances[i].hidden        = false;
        }

        ogt_vox_group rootGroup{};
        rootGroup.transform          = ogt_vox_transform_get_identity();
        rootGroup.parent_group_index = k_invalid_group_index;
        rootGroup.layer_index        = 0u;
        rootGroup.hidden             = false;

        ogt_vox_layer layer{};
        layer.name   = "Default";
        layer.hidden = false;

        ogt_vox_scene scene{};
        scene.num_models    = static_cast<uint32_t>(tileCount);
        scene.models        = modelPtrs.data();
        scene.num_instances = static_cast<uint32_t>(tileCount);
        scene.instances     = instances.data();
        scene.num_layers    = 1u;
        scene.layers        = &layer;
        scene.num_groups    = 1u;
        scene.groups        = &rootGroup;

        size_t tableSize = colorTable.getSize();
        for (uint32_t i = 0u; i < 256u; i++)
        {
            if (i < tableSize)
            {
                glm::vec4 srgb         = colorTable.getColor(i).toSRGB();
                scene.palette.color[i] = { static_cast<uint8_t>(std::clamp(std::round(srgb.r * 255.0f), 0.0f, 255.0f)),
                                           static_cast<uint8_t>(std::clamp(std::round(srgb.g * 255.0f), 0.0f, 255.0f)),
                                           static_cast<uint8_t>(std::clamp(std::round(srgb.b * 255.0f), 0.0f, 255.0f)),
                                           static_cast<uint8_t>(std::clamp(std::round(srgb.a * 255.0f), 0.0f, 255.0f)) };
            }
            else
            {
                scene.palette.color[i] = { 200u, 200u, 200u, 255u };
            }
        }

        uint32_t bufferSize = 0u;
        uint8_t* buffer     = ogt_vox_write_scene(&scene, &bufferSize);
        if (!buffer || bufferSize == 0u)
        {
            return {};
        }

        std::vector<uint8_t> output(buffer, buffer + bufferSize);
        ogt_vox_free(buffer);
        return output;
    }

    void VoxIO::saveToFile(const std::string& filePath, const SVO<uint8_t>& svo, const Interpolation::ColorTable& colorTable)
    {
        std::vector<uint8_t> bytes = saveToBytes(svo, colorTable);
        std::ofstream        output(filePath, std::ios::binary);
        if (!output.is_open())
        {
            throw std::runtime_error("Could not open VOX file for writing: " + filePath);
        }
        std::string raw(bytes.begin(), bytes.end());
        output.write(raw.data(), static_cast<std::streamsize>(raw.size()));
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

namespace CADacomb
{
    TEST_CASE("VoxIO/SaveAndLoadRoundTrip")
    {
        SVO<uint8_t> svo(8u, static_cast<uint8_t>(0), MostPrevalentExceptMergeStrategy<uint8_t, 0>::instance());
        svo.setVoxel(glm::ivec3(0, 0, 0), static_cast<uint8_t>(1));
        svo.setVoxel(glm::ivec3(2, 3, 1), static_cast<uint8_t>(2));
        svo.setVoxel(glm::ivec3(3, 1, 2), static_cast<uint8_t>(3));

        Interpolation::ColorTable palette({ Interpolation::Color(0.0f, 0.0f, 0.0f, 0.0f),
                                            Interpolation::Color::fromSRGB(1.0f, 0.0f, 0.0f, 1.0f),
                                            Interpolation::Color::fromSRGB(0.0f, 1.0f, 0.0f, 1.0f),
                                            Interpolation::Color::fromSRGB(0.0f, 0.0f, 1.0f, 1.0f) });

        std::vector<uint8_t> bytes = VoxIO::saveToBytes(svo, palette);
        REQUIRE_FALSE(bytes.empty());

        VoxSceneData loaded = VoxIO::loadFromBytes(bytes);
        REQUIRE(loaded.hasSVO());
        CHECK(loaded.svo->getDimension() == 4u);
        CHECK(loaded.svo->getVoxel(glm::ivec3(0, 0, 0)) == 1u);
        CHECK(loaded.svo->getVoxel(glm::ivec3(2, 3, 1)) == 2u);
        CHECK(loaded.svo->getVoxel(glm::ivec3(3, 1, 2)) == 3u);
        CHECK(loaded.svo->getVoxel(glm::ivec3(1, 1, 1)) == 0u);
        REQUIRE(loaded.colorTable.getSize() == 256u);
        CHECK(loaded.colorTable.getColor(1).r == Catch::Approx(1.0f).margin(0.02f));
        CHECK(loaded.colorTable.getColor(2).g == Catch::Approx(1.0f).margin(0.02f));
        CHECK(loaded.colorTable.getColor(3).b == Catch::Approx(1.0f).margin(0.02f));
    }

    TEST_CASE("VoxIO/MultiModelTilingRoundTripAbove256")
    {
        SVO<uint8_t> svo(512u, static_cast<uint8_t>(0), MostPrevalentExceptMergeStrategy<uint8_t, 0>::instance());
        svo.setVoxel(glm::ivec3(0, 0, 0), static_cast<uint8_t>(1));
        svo.setVoxel(glm::ivec3(255, 10, 20), static_cast<uint8_t>(2));
        svo.setVoxel(glm::ivec3(256, 10, 20), static_cast<uint8_t>(3));
        svo.setVoxel(glm::ivec3(300, 310, 400), static_cast<uint8_t>(4));
        svo.setVoxel(glm::ivec3(511, 511, 511), static_cast<uint8_t>(5));

        Interpolation::ColorTable palette({ Interpolation::Color(0.0f, 0.0f, 0.0f, 0.0f),
                                            Interpolation::Color::fromSRGB(1.0f, 0.0f, 0.0f, 1.0f),
                                            Interpolation::Color::fromSRGB(0.0f, 1.0f, 0.0f, 1.0f),
                                            Interpolation::Color::fromSRGB(0.0f, 0.0f, 1.0f, 1.0f),
                                            Interpolation::Color::fromSRGB(1.0f, 1.0f, 0.0f, 1.0f),
                                            Interpolation::Color::fromSRGB(1.0f, 0.0f, 1.0f, 1.0f) });

        std::vector<uint8_t> bytes = VoxIO::saveToBytes(svo, palette);
        REQUIRE_FALSE(bytes.empty());

        VoxSceneData loaded = VoxIO::loadFromBytes(bytes);
        REQUIRE(loaded.hasSVO());
        CHECK(loaded.svo->getDimension() == 512u);
        CHECK(loaded.svo->getVoxel(glm::ivec3(0, 0, 0)) == 1u);
        CHECK(loaded.svo->getVoxel(glm::ivec3(255, 10, 20)) == 2u);
        CHECK(loaded.svo->getVoxel(glm::ivec3(256, 10, 20)) == 3u);
        CHECK(loaded.svo->getVoxel(glm::ivec3(300, 310, 400)) == 4u);
        CHECK(loaded.svo->getVoxel(glm::ivec3(511, 511, 511)) == 5u);
        CHECK(loaded.svo->getVoxel(glm::ivec3(255, 10, 21)) == 0u);
        CHECK(loaded.svo->getVoxel(glm::ivec3(510, 511, 511)) == 0u);
        CHECK(loaded.colorTable.getColor(4).r == Catch::Approx(1.0f).margin(0.02f));
        CHECK(loaded.colorTable.getColor(4).g == Catch::Approx(1.0f).margin(0.02f));
        CHECK(loaded.colorTable.getColor(5).r == Catch::Approx(1.0f).margin(0.02f));
        CHECK(loaded.colorTable.getColor(5).b == Catch::Approx(1.0f).margin(0.02f));
    }
}
#endif
