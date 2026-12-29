#pragma once

#include <fstream>
#include <istream>
#include <memory>
#include <nlohmann/json.hpp>
#include <ostream>
#include <stdexcept>
#include <string>

#include "CADacomb/Core/Binary/BinaryReader.h"
#include "CADacomb/Core/Binary/BinaryWriter.h"
#include "CADacomb/Core/Util/AABB3.h"
#include "CADacomb/Core/Util/ProgressBar.h"
#include "CADacomb/Geometry/Volume/MergeStrategy/MergeStrategyType.h"
#include "CADacomb/Geometry/Volume/SVO/AnySVO.h"
#include "CADacomb/Geometry/Volume/SVO/Datatype.h"
#include "CADacomb/Geometry/Volume/SVO/SVO.h"

namespace CADacomb
{
    // Loads and saves SVO octrees and bounding boxes from and to the CADACOMBSVO file format.
    class SVOFile final
    {
      public:
        SVOFile();
        virtual ~SVOFile();

        template<typename T>
        static void save(const std::string& filePath, const SVO<T>& svo, const AABB3& aabb);
        template<typename T>
        static void save(std::ostream& stream, const SVO<T>& svo, const AABB3& aabb);

        static void save(const std::string& filePath, const AnySVO& anySvo, const AABB3& aabb);
        static void save(std::ostream& stream, const AnySVO& anySvo, const AABB3& aabb);

        template<typename T>
        static std::unique_ptr<SVO<T>> load(const std::string& filePath, AABB3& outAABB);
        template<typename T>
        static std::unique_ptr<SVO<T>> load(std::istream& stream, AABB3& outAABB);

        static std::unique_ptr<AnySVO> load(const std::string& filePath, AABB3& outAABB);
        static std::unique_ptr<AnySVO> load(std::istream& stream, AABB3& outAABB);

      private:
        static void                    writeMagicAndHeader(std::ostream& stream, const nlohmann::json& header);
        static nlohmann::json          parseHeader(std::istream& stream);
        static std::unique_ptr<AnySVO> loadAny(std::istream& stream, const nlohmann::json& header, AABB3& outAABB);

        template<typename T>
        static std::unique_ptr<SVO<T>> loadFromStreamWithHeader(std::istream& stream, const nlohmann::json& header, AABB3& outAABB);
    };
}

namespace CADacomb
{
    template<typename T>
    void SVOFile::save(const std::string& filePath, const SVO<T>& svo, const AABB3& aabb)
    {
        std::ofstream stream(filePath, std::ios::binary);
        if (!stream.is_open())
        {
            throw std::runtime_error("Could not open file for writing: " + filePath);
        }
        save(stream, svo, aabb);
    }

    template<typename T>
    void SVOFile::save(std::ostream& stream, const SVO<T>& svo, const AABB3& aabb)
    {
        nlohmann::json header;
        header["version"] = 1;
        header["aabb"]    = {
            { "min", { aabb.getMin().x, aabb.getMin().y, aabb.getMin().z } },
            { "max", { aabb.getMax().x, aabb.getMax().y, aabb.getMax().z } }
        };
        header["dimension"]     = svo.getDimension();
        header["mergeStrategy"] = toString(getMergeStrategyType(svo.getMergeStrategy()));
        header["datatype"]      = toString(getDatatype<T>());

        writeMagicAndHeader(stream, header);
        BinaryWriter writer(stream);

        const auto& nodes     = svo.getRaw();
        uint64_t    nodeCount = static_cast<uint64_t>(nodes.size());
        writer << nodeCount;

        ProgressBar bar(nodes.size(), "Saving SVO nodes");
        for (size_t i = 0; i < nodes.size(); i++)
        {
            const auto& node         = nodes[i];
            uint32_t    childPointer = node.childPointer;
            writer << childPointer;

            if constexpr (std::is_same_v<T, bool>)
            {
                uint8_t boolByte = node.value ? 1 : 0;
                writer << boolByte;
            }
            else
            {
                writer << node.value;
            }

            bar.addProgress(1);
            if (bar.isCanceled())
            {
                throw std::runtime_error("Saving SVO canceled");
            }
        }

        uint64_t parentCount = 0;
        writer << parentCount;

        const auto& freeBlocks     = svo.getFreeBlocks();
        uint64_t    freeBlockCount = static_cast<uint64_t>(freeBlocks.size());
        writer << freeBlockCount;
        if (freeBlockCount > 0)
        {
            writer << freeBlocks;
        }
    }

    template<typename T>
    std::unique_ptr<SVO<T>> SVOFile::load(const std::string& filePath, AABB3& outAABB)
    {
        std::ifstream stream(filePath, std::ios::binary);
        if (!stream.is_open())
        {
            throw std::runtime_error("Could not open file for reading: " + filePath);
        }
        return load<T>(stream, outAABB);
    }

    template<typename T>
    std::unique_ptr<SVO<T>> SVOFile::load(std::istream& stream, AABB3& outAABB)
    {
        nlohmann::json header = parseHeader(stream);
        return loadFromStreamWithHeader<T>(stream, header, outAABB);
    }

    template<typename T>
    std::unique_ptr<SVO<T>> SVOFile::loadFromStreamWithHeader(std::istream& stream, const nlohmann::json& header, AABB3& outAABB)
    {
        uint32_t    dimension        = header.value("dimension", 0u);
        std::string mergeStrategyStr = header.value("mergeStrategy", "");

        if (header.contains("aabb"))
        {
            const auto& aabbJson = header.at("aabb");
            if (aabbJson.contains("min") && aabbJson.at("min").is_array() && aabbJson.at("min").size() >= 3 && aabbJson.contains("max") && aabbJson.at("max").is_array() &&
                aabbJson.at("max").size() >= 3)
            {
                glm::dvec3 minPoint(aabbJson.at("min").at(0).get<double>(), aabbJson.at("min").at(1).get<double>(), aabbJson.at("min").at(2).get<double>());
                glm::dvec3 maxPoint(aabbJson.at("max").at(0).get<double>(), aabbJson.at("max").at(1).get<double>(), aabbJson.at("max").at(2).get<double>());
                outAABB = AABB3(minPoint, maxPoint);
            }
        }

        BinaryReader reader(stream);
        uint64_t     nodeCount = 0;
        reader >> nodeCount;
        if (!stream)
        {
            throw std::runtime_error("Failed to read node count");
        }

        ProgressBar             bar(nodeCount, "Loading SVO nodes");
        PagedVector<SVONode<T>> nodes(nodeCount);
        for (uint64_t i = 0; i < nodeCount; i++)
        {
            uint32_t childPointer = 0xFFFFFFFF;
            reader >> childPointer;
            T value{};
            if constexpr (std::is_same_v<T, bool>)
            {
                uint8_t boolByte = 0;
                reader >> boolByte;
                value = (boolByte != 0);
            }
            else
            {
                reader >> value;
            }
            nodes[i].childPointer = childPointer;
            nodes[i].value        = value;

            bar.addProgress(1);
            if (bar.isCanceled())
            {
                throw std::runtime_error("Loading SVO canceled");
            }
        }

        uint64_t parentCount = 0;
        reader >> parentCount;
        if (!stream)
        {
            throw std::runtime_error("Failed to read parent count");
        }
        if (parentCount > 0)
        {
            stream.seekg(static_cast<std::streamoff>(parentCount * sizeof(uint32_t)), std::ios::cur);
        }

        uint64_t freeBlockCount = 0;
        reader >> freeBlockCount;
        if (!stream)
        {
            throw std::runtime_error("Failed to read free block count");
        }
        std::vector<uint32_t> freeBlocks(freeBlockCount);
        if (freeBlockCount > 0)
        {
            reader >> freeBlocks;
        }

        const MergeStrategy<T>& strategy = getMergeStrategyInstance<T>(mergeStrategyStr);
        return std::make_unique<SVO<T>>(dimension, std::move(nodes), std::move(freeBlocks), strategy);
    }
}
