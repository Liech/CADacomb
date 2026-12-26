#include "CADacombRender/SDFCompute/GpuSdfToSVOConverter.h"

#include "CADacomb/Core/Util/ProgressBar.h"
#include "CADacomb/Geometry/SDF/Sdf.h"
#include "CADacomb/Geometry/Volume/MergeStrategy/MostPrevalentExceptMergeStrategy.h"
#include "CADacombRender/SDFCompute/SdfComputeParams.h"
#include "CADacombRender/SDFCompute/SdfSlangBuilder.h"
#include "Vulcant/Interface/Resource/VulcantBuffer.h"
#include "Vulcant/Interface/Resource/VulcantResource.h"
#include "Vulcant/Interface/Resource/VulcantSet.h"
#include "Vulcant/Interface/VulcantComputeCommand.h"
#include "Vulcant/Interface/VulcantDevice.h"
#include "Vulcant/Interface/VulcantShader.h"

#include <algorithm>
#include <array>
#include <exception>
#include <glm/glm.hpp>
#include <mutex>
#include <sstream>
#include <utility>
#include <vector>

namespace CADacomb::Render
{
    GpuSdfToSVOConverter::GpuSdfToSVOConverter(Vulcant::VulcantDevice& deviceInput)
      : device(deviceInput)
    {
    }

    GpuSdfToSVOConverter::~GpuSdfToSVOConverter() {}

    std::string GpuSdfToSVOConverter::buildClassifyShaderSource(const CADacomb::Sdf& sdf)
    {
        std::ostringstream out;
        out << R"SLANG(struct SdfComputeParams
{
    float4 aabbMin;
    float4 voxelSize;
    uint4  counts;
};

[[vk::binding(0, 0)]] ConstantBuffer<SdfComputeParams> params;
)SLANG";
        out << SdfSlangBuilder::emitSlangSdfModule(sdf, 1u);
        out << R"SLANG(
[[vk::binding(10, 0)]] StructuredBuffer<uint4>  boxes;
[[vk::binding(11, 0)]] RWStructuredBuffer<uint> results;

[shader("compute")]
[numthreads(64, 1, 1)]
void main(uint3 dispatchThreadId : SV_DispatchThreadID)
{
    uint idx = dispatchThreadId.x;
    if (idx >= params.counts.x)
    {
        return;
    }

    uint4  box     = boxes[idx];
    float  boxSize = float(box.w);
    float3 center  = params.aabbMin.xyz + (float3(box.xyz) + float3(0.5 * max(boxSize, 1.0))) * params.voxelSize.xyz;
    float  d       = _sampleSdf(center, params.voxelSize.w);

    if (box.w == 0u)
    {
        results[idx] = (d < 0.0) ? 1u : 0u;
        return;
    }

    float radius = boxSize * params.aabbMin.w;
    if (d > radius)
    {
        results[idx] = 0u;
    }
    else if (d < -radius)
    {
        results[idx] = 1u;
    }
    else
    {
        results[idx] = 2u;
    }
}
)SLANG";
        return out.str();
    }

    std::string GpuSdfToSVOConverter::buildEvalBlockShaderSource(const CADacomb::Sdf& sdf)
    {
        std::ostringstream out;
        out << R"SLANG(struct SdfComputeParams
{
    float4 aabbMin;
    float4 voxelSize;
    uint4  counts;
};

[[vk::binding(0, 0)]] ConstantBuffer<SdfComputeParams> params;
)SLANG";
        out << SdfSlangBuilder::emitSlangSdfModule(sdf, 1u);
        out << R"SLANG(
[[vk::binding(10, 0)]] StructuredBuffer<uint4>  blocks;
[[vk::binding(11, 0)]] RWStructuredBuffer<uint> blockMasks;

groupshared uint sharedMask[2];

[shader("compute")]
[numthreads(4, 4, 4)]
void main(uint3 groupId : SV_GroupID, uint3 groupThreadId : SV_GroupThreadID)
{
    uint blockIdx = groupId.x;
    uint lx       = groupThreadId.x;
    uint ly       = groupThreadId.y;
    uint lz       = groupThreadId.z;
    uint bitIdx   = lx + (ly << 2u) + (lz << 4u);

    if (bitIdx == 0u)
    {
        sharedMask[0] = 0u;
        sharedMask[1] = 0u;
    }
    GroupMemoryBarrierWithGroupSync();

    if (blockIdx < params.counts.x)
    {
        uint4  blk = blocks[blockIdx];
        float3 p   = params.aabbMin.xyz + (float3(float(blk.x + lx), float(blk.y + ly), float(blk.z + lz)) + float3(0.5)) * params.voxelSize.xyz;
        float  d   = _sampleSdf(p, params.voxelSize.w);
        if (d < 0.0)
        {
            InterlockedOr(sharedMask[bitIdx >> 5u], 1u << (bitIdx & 31u));
        }
    }
    GroupMemoryBarrierWithGroupSync();

    if (blockIdx < params.counts.x && bitIdx == 0u)
    {
        blockMasks[blockIdx * 2u + 0u] = sharedMask[0];
        blockMasks[blockIdx * 2u + 1u] = sharedMask[1];
    }
}
)SLANG";
        return out.str();
    }

    uint32_t GpuSdfToSVOConverter::allocateNodeBlock(CADacomb::PagedVector<CADacomb::SVONode<bool>>& nodes, std::vector<uint32_t>& freeBlocks)
    {
        if (!freeBlocks.empty())
        {
            uint32_t ptr = freeBlocks.back();
            freeBlocks.pop_back();
            return ptr;
        }
        uint32_t ptr = static_cast<uint32_t>(nodes.size());
        nodes.resize(static_cast<size_t>(ptr) + 8u);
        return ptr;
    }

    std::unique_ptr<CADacomb::SVO<bool>> GpuSdfToSVOConverter::convert(const CADacomb::Sdf& sdf, uint32_t dimension, std::string& outError)
    {
        outError.clear();
        if (dimension == 0u || (dimension & (dimension - 1u)) != 0u)
        {
            outError = "Dimension must be a positive power of two.";
            return nullptr;
        }

        std::lock_guard<std::mutex> deviceLock(SdfSlangBuilder::getComputeMutex());

        std::unique_ptr<Vulcant::VulcantShader> classifyShader;
        std::unique_ptr<Vulcant::VulcantShader> evalBlockShader;
        try
        {
            classifyShader  = device.createSlangShader(buildClassifyShaderSource(sdf));
            evalBlockShader = device.createSlangShader(buildEvalBlockShaderSource(sdf));
        }
        catch (const std::exception& e)
        {
            outError = e.what();
            return nullptr;
        }

        if (!classifyShader || !evalBlockShader)
        {
            outError = "Failed to compile SDF compute shaders.";
            return nullptr;
        }

        SdfGpuInputs gpuInputs;
        SdfSlangBuilder::collectInputs(sdf, gpuInputs);

        auto paramsUbo             = device.createUniform(1, sizeof(SdfComputeParams));
        auto numbersBuffer         = device.createBuffer(gpuInputs.numbers.size(), sizeof(float), false);
        auto gradientHeadersBuffer = device.createBuffer(gpuInputs.gradientHeaders.size(), sizeof(glm::uvec4), false);
        auto gradientStopsBuffer   = device.createBuffer(gpuInputs.gradientStops.size(), sizeof(glm::vec4), false);
        auto childTransformsBuffer = device.createBuffer(gpuInputs.childTransforms.size(), sizeof(SdfGpuChildData), false);
        auto curveHeadersBuffer    = device.createBuffer(gpuInputs.curveHeaders.size(), sizeof(SdfGpuCurveHeader), false);
        auto curveSegmentsBuffer   = device.createBuffer(gpuInputs.curveSegments.size(), sizeof(SdfGpuCurveSegment), false);
        auto gridHeadersBuffer     = device.createBuffer(gpuInputs.gridHeaders.size(), sizeof(SdfGpuGridHeader), false);
        auto gridCellsBuffer       = device.createBuffer(gpuInputs.gridCells.size(), sizeof(SdfGpuGridCell), false);
        auto gridIndicesBuffer     = device.createBuffer(gpuInputs.gridIndices.size(), sizeof(uint32_t), false);

        numbersBuffer->uploadToGPU(gpuInputs.numbers.data(), gpuInputs.numbers.size(), 0);
        gradientHeadersBuffer->uploadToGPU(gpuInputs.gradientHeaders.data(), gpuInputs.gradientHeaders.size(), 0);
        gradientStopsBuffer->uploadToGPU(gpuInputs.gradientStops.data(), gpuInputs.gradientStops.size(), 0);
        childTransformsBuffer->uploadToGPU(gpuInputs.childTransforms.data(), gpuInputs.childTransforms.size(), 0);
        curveHeadersBuffer->uploadToGPU(gpuInputs.curveHeaders.data(), gpuInputs.curveHeaders.size(), 0);
        curveSegmentsBuffer->uploadToGPU(gpuInputs.curveSegments.data(), gpuInputs.curveSegments.size(), 0);
        gridHeadersBuffer->uploadToGPU(gpuInputs.gridHeaders.data(), gpuInputs.gridHeaders.size(), 0);
        gridCellsBuffer->uploadToGPU(gpuInputs.gridCells.data(), gpuInputs.gridCells.size(), 0);
        gridIndicesBuffer->uploadToGPU(gpuInputs.gridIndices.data(), gpuInputs.gridIndices.size(), 0);

        constexpr uint32_t maxClassifyBatch = 262144u;
        constexpr uint32_t maxBlockBatch    = 32768u;

        auto boxesBuffer      = device.createBuffer(maxClassifyBatch, sizeof(glm::uvec4), false);
        auto classifyOutBuf   = device.createBuffer(maxClassifyBatch, sizeof(uint32_t), false);
        auto blocksBuffer     = device.createBuffer(maxBlockBatch, sizeof(glm::uvec4), false);
        auto blockMasksOutBuf = device.createBuffer(static_cast<size_t>(maxBlockBatch) * 2u, sizeof(uint32_t), false);

        std::vector<std::vector<std::shared_ptr<Vulcant::VulcantResource>>> classifySets;
        classifySets.push_back({ paramsUbo->asResource(),
                                 numbersBuffer->asResource(),
                                 gradientHeadersBuffer->asResource(),
                                 gradientStopsBuffer->asResource(),
                                 childTransformsBuffer->asResource(),
                                 curveHeadersBuffer->asResource(),
                                 curveSegmentsBuffer->asResource(),
                                 gridHeadersBuffer->asResource(),
                                 gridCellsBuffer->asResource(),
                                 gridIndicesBuffer->asResource(),
                                 boxesBuffer->asResource(),
                                 classifyOutBuf->asResource() });
        auto classifySet = device.createSet(classifySets, *classifyShader);

        std::vector<std::vector<std::shared_ptr<Vulcant::VulcantResource>>> evalBlockSets;
        evalBlockSets.push_back({ paramsUbo->asResource(),
                                  numbersBuffer->asResource(),
                                  gradientHeadersBuffer->asResource(),
                                  gradientStopsBuffer->asResource(),
                                  childTransformsBuffer->asResource(),
                                  curveHeadersBuffer->asResource(),
                                  curveSegmentsBuffer->asResource(),
                                  gridHeadersBuffer->asResource(),
                                  gridCellsBuffer->asResource(),
                                  gridIndicesBuffer->asResource(),
                                  blocksBuffer->asResource(),
                                  blockMasksOutBuf->asResource() });
        auto evalBlockSet = device.createSet(evalBlockSets, *evalBlockShader);

        auto computeCmd = device.createComputeCommand();

        const glm::dvec3 aabbMinD   = sdf.getAABB().getMin();
        const glm::dvec3 aabbSizeD  = sdf.getAABB().getSize();
        const glm::dvec3 voxelSizeD = aabbSizeD / static_cast<double>(dimension);
        const double     diagScaleD = 0.5 * glm::length(voxelSizeD);

        SdfComputeParams params;
        params.aabbMin   = glm::vec4(static_cast<float>(aabbMinD.x), static_cast<float>(aabbMinD.y), static_cast<float>(aabbMinD.z), static_cast<float>(diagScaleD));
        params.voxelSize = glm::vec4(static_cast<float>(voxelSizeD.x), static_cast<float>(voxelSizeD.y), static_cast<float>(voxelSizeD.z), 0.0f);

        auto runClassifyBatch = [&](const std::vector<glm::uvec4>& allBoxes, std::vector<uint32_t>& outResults) -> void
        {
            outResults.resize(allBoxes.size());
            size_t processed = 0;
            while (processed < allBoxes.size())
            {
                uint32_t batchCount = static_cast<uint32_t>(std::min<size_t>(maxClassifyBatch, allBoxes.size() - processed));
                params.counts       = glm::uvec4(batchCount, 0u, 0u, 0u);
                paramsUbo->uploadToGPU(&params, 1, 0);
                boxesBuffer->uploadToGPU(allBoxes.data() + processed, batchCount, 0);

                uint32_t groupsX = (batchCount + 63u) / 64u;
                computeCmd->wait();
                computeCmd->startRecord();
                computeCmd->add(glm::ivec3(static_cast<int>(groupsX), 1, 1), *classifySet, *classifyShader);
                computeCmd->addBarrier(*classifyOutBuf);
                computeCmd->endRecord();
                computeCmd->runSync();

                classifyOutBuf->downloadFromGPU(outResults.data() + processed, batchCount, 0);
                processed += batchCount;
            }
        };

        const auto& strategy = CADacomb::MostPrevalentExceptMergeStrategy<bool, false>::instance();

        CADacomb::PagedVector<CADacomb::SVONode<bool>> nodes;
        std::vector<uint32_t>                          freeBlocks;
        nodes.emplace_back();
        nodes[0].value        = false;
        nodes[0].childPointer = 0xFFFFFFFFu;

        if (dimension == 1u)
        {
            std::vector<glm::uvec4> singleBox = { glm::uvec4(0u, 0u, 0u, 0u) };
            std::vector<uint32_t>   res;
            runClassifyBatch(singleBox, res);
            nodes[0].value = (res[0] != 0u);
            return std::make_unique<CADacomb::SVO<bool>>(dimension, std::move(nodes), std::move(freeBlocks), strategy);
        }

        if (dimension == 2u)
        {
            std::vector<glm::uvec4> voxelBoxes;
            voxelBoxes.reserve(8);
            for (uint32_t i = 0u; i < 8u; i++)
            {
                voxelBoxes.emplace_back((i & 1u) ? 1u : 0u, (i & 2u) ? 1u : 0u, (i & 4u) ? 1u : 0u, 0u);
            }
            std::vector<uint32_t> res;
            runClassifyBatch(voxelBoxes, res);

            std::array<bool, 8> vals;
            bool                allSame = true;
            for (uint32_t i = 0u; i < 8u; i++)
            {
                vals[i] = (res[i] != 0u);
                if (vals[i] != vals[0])
                {
                    allSame = false;
                }
            }
            if (allSame)
            {
                nodes[0].value = vals[0];
            }
            else
            {
                uint32_t childPtr     = allocateNodeBlock(nodes, freeBlocks);
                nodes[0].childPointer = childPtr;
                for (uint32_t i = 0u; i < 8u; i++)
                {
                    nodes[childPtr + i].value        = vals[i];
                    nodes[childPtr + i].childPointer = 0xFFFFFFFFu;
                }
                nodes[0].value = strategy.merge(vals);
            }
            return std::make_unique<CADacomb::SVO<bool>>(dimension, std::move(nodes), std::move(freeBlocks), strategy);
        }

        uint32_t totalLevels = 0u;
        for (uint32_t d = dimension; d >= 4u; d >>= 1u)
        {
            totalLevels++;
        }

        CADacomb::ProgressBar progressBar(static_cast<size_t>(totalLevels) + 1u, "Converting SDF to SVO (GPU)");

        std::vector<uint32_t>   activeNodeIndices = { 0u };
        std::vector<glm::uvec4> activeBoxes       = { glm::uvec4(0u, 0u, 0u, dimension) };
        std::vector<uint32_t>   classifyResults;

        std::vector<std::vector<std::pair<uint32_t, uint32_t>>> levelParents;

        uint32_t curDim = dimension;
        while (curDim > 4u && !activeNodeIndices.empty())
        {
            if (progressBar.isCanceled())
            {
                outError = "Canceled";
                return nullptr;
            }

            runClassifyBatch(activeBoxes, classifyResults);

            std::vector<uint32_t>                      nextNodeIndices;
            std::vector<glm::uvec4>                    nextBoxes;
            std::vector<std::pair<uint32_t, uint32_t>> parentsThisLevel;

            uint32_t half = curDim >> 1u;
            for (size_t i = 0; i < activeNodeIndices.size(); i++)
            {
                uint32_t nodeIdx = activeNodeIndices[i];
                uint32_t cls     = classifyResults[i];
                if (cls == 0u || cls == 1u)
                {
                    nodes[nodeIdx].value        = (cls == 1u);
                    nodes[nodeIdx].childPointer = 0xFFFFFFFFu;
                    continue;
                }

                uint32_t childPtr           = allocateNodeBlock(nodes, freeBlocks);
                nodes[nodeIdx].childPointer = childPtr;
                parentsThisLevel.emplace_back(nodeIdx, childPtr);

                const glm::uvec4& box = activeBoxes[i];
                for (uint32_t c = 0u; c < 8u; c++)
                {
                    uint32_t cx = box.x + ((c & 1u) ? half : 0u);
                    uint32_t cy = box.y + ((c & 2u) ? half : 0u);
                    uint32_t cz = box.z + ((c & 4u) ? half : 0u);
                    nextNodeIndices.push_back(childPtr + c);
                    nextBoxes.emplace_back(cx, cy, cz, half);
                }
            }

            levelParents.push_back(std::move(parentsThisLevel));
            activeNodeIndices = std::move(nextNodeIndices);
            activeBoxes       = std::move(nextBoxes);
            curDim            = half;
            progressBar.addProgress(1);
        }

        if (!activeNodeIndices.empty())
        {
            if (progressBar.isCanceled())
            {
                outError = "Canceled";
                return nullptr;
            }

            runClassifyBatch(activeBoxes, classifyResults);

            std::vector<uint32_t>   leafNodeIndices;
            std::vector<glm::uvec4> leafBlocks;
            for (size_t i = 0; i < activeNodeIndices.size(); i++)
            {
                uint32_t nodeIdx = activeNodeIndices[i];
                uint32_t cls     = classifyResults[i];
                if (cls == 0u || cls == 1u)
                {
                    nodes[nodeIdx].value        = (cls == 1u);
                    nodes[nodeIdx].childPointer = 0xFFFFFFFFu;
                }
                else
                {
                    leafNodeIndices.push_back(nodeIdx);
                    leafBlocks.emplace_back(activeBoxes[i].x, activeBoxes[i].y, activeBoxes[i].z, 0u);
                }
            }
            progressBar.addProgress(1);

            std::vector<uint32_t> batchMasks(static_cast<size_t>(maxBlockBatch) * 2u, 0u);
            size_t                processed = 0;
            while (processed < leafBlocks.size())
            {
                if (progressBar.isCanceled())
                {
                    outError = "Canceled";
                    return nullptr;
                }

                uint32_t batchCount = static_cast<uint32_t>(std::min<size_t>(maxBlockBatch, leafBlocks.size() - processed));
                params.counts       = glm::uvec4(batchCount, 0u, 0u, 0u);
                paramsUbo->uploadToGPU(&params, 1, 0);
                blocksBuffer->uploadToGPU(leafBlocks.data() + processed, batchCount, 0);

                computeCmd->wait();
                computeCmd->startRecord();
                computeCmd->add(glm::ivec3(static_cast<int>(batchCount), 1, 1), *evalBlockSet, *evalBlockShader);
                computeCmd->addBarrier(*blockMasksOutBuf);
                computeCmd->endRecord();
                computeCmd->runSync();

                blockMasksOutBuf->downloadFromGPU(batchMasks.data(), static_cast<size_t>(batchCount) * 2u, 0);

                for (uint32_t b = 0u; b < batchCount; b++)
                {
                    uint32_t nodeIdx = leafNodeIndices[processed + b];
                    uint32_t loMask  = batchMasks[static_cast<size_t>(b) * 2u + 0u];
                    uint32_t hiMask  = batchMasks[static_cast<size_t>(b) * 2u + 1u];

                    if (loMask == 0u && hiMask == 0u)
                    {
                        nodes[nodeIdx].value        = false;
                        nodes[nodeIdx].childPointer = 0xFFFFFFFFu;
                        continue;
                    }
                    if (loMask == 0xFFFFFFFFu && hiMask == 0xFFFFFFFFu)
                    {
                        nodes[nodeIdx].value        = true;
                        nodes[nodeIdx].childPointer = 0xFFFFFFFFu;
                        continue;
                    }

                    std::array<bool, 8>                subUniform;
                    std::array<bool, 8>                subMergedVal;
                    std::array<std::array<bool, 8>, 8> subLeaves;

                    for (uint32_t c = 0u; c < 8u; c++)
                    {
                        uint32_t bx = (c & 1u) ? 2u : 0u;
                        uint32_t by = (c & 2u) ? 2u : 0u;
                        uint32_t bz = (c & 4u) ? 2u : 0u;

                        std::array<bool, 8>& leaves = subLeaves[c];
                        for (uint32_t i = 0u; i < 8u; i++)
                        {
                            uint32_t lx     = bx + (i & 1u);
                            uint32_t ly     = by + ((i >> 1u) & 1u);
                            uint32_t lz     = bz + ((i >> 2u) & 1u);
                            uint32_t bitIdx = lx + (ly << 2u) + (lz << 4u);
                            uint32_t word   = (bitIdx < 32u) ? loMask : hiMask;
                            leaves[i]       = ((word >> (bitIdx & 31u)) & 1u) != 0u;
                        }

                        bool v0         = leaves[0];
                        bool same       = (v0 == leaves[1]) && (v0 == leaves[2]) && (v0 == leaves[3]) && (v0 == leaves[4]) && (v0 == leaves[5]) && (v0 == leaves[6]) && (v0 == leaves[7]);
                        subUniform[c]   = same;
                        subMergedVal[c] = same ? v0 : strategy.merge(leaves);
                    }

                    uint32_t childPtr           = allocateNodeBlock(nodes, freeBlocks);
                    nodes[nodeIdx].childPointer = childPtr;

                    for (uint32_t c = 0u; c < 8u; c++)
                    {
                        uint32_t childIdx     = childPtr + c;
                        nodes[childIdx].value = subMergedVal[c];
                        if (subUniform[c])
                        {
                            nodes[childIdx].childPointer = 0xFFFFFFFFu;
                        }
                        else
                        {
                            uint32_t leafPtr             = allocateNodeBlock(nodes, freeBlocks);
                            nodes[childIdx].childPointer = leafPtr;
                            const auto& leaves           = subLeaves[c];
                            for (uint32_t i = 0u; i < 8u; i++)
                            {
                                nodes[leafPtr + i].value        = leaves[i];
                                nodes[leafPtr + i].childPointer = 0xFFFFFFFFu;
                            }
                        }
                    }

                    nodes[nodeIdx].value = strategy.merge(subMergedVal);
                }

                processed += batchCount;
            }
        }
        else
        {
            progressBar.addProgress(1);
        }

        for (size_t lvl = levelParents.size(); lvl > 0; lvl--)
        {
            const auto& parents = levelParents[lvl - 1];
            for (const auto& [nodeIdx, childPtr] : parents)
            {
                bool                allLeaves = true;
                bool                allSame   = true;
                bool                firstVal  = nodes[childPtr].value;
                std::array<bool, 8> childVals;

                for (uint32_t i = 0u; i < 8u; i++)
                {
                    const auto& child = nodes[childPtr + i];
                    childVals[i]      = child.value;
                    if (child.childPointer != 0xFFFFFFFFu)
                    {
                        allLeaves = false;
                    }
                    if (child.value != firstVal)
                    {
                        allSame = false;
                    }
                }

                if (allLeaves && allSame)
                {
                    nodes[nodeIdx].value        = firstVal;
                    nodes[nodeIdx].childPointer = 0xFFFFFFFFu;
                    freeBlocks.push_back(childPtr);
                }
                else
                {
                    nodes[nodeIdx].value = strategy.merge(childVals);
                }
            }
        }

        progressBar.addProgress(1);
        return std::make_unique<CADacomb::SVO<bool>>(dimension, std::move(nodes), std::move(freeBlocks), strategy);
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Geometry/SDF/CpuSdfToSVOConverter.h"
#include "Vulcant/VulcantV/VulcantVDevice.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("GpuSdfToSVOConverter/MatchesCpuSphereSdf")
{
    Vulcant::VulcantV::VulcantVDevice device({}, false);
    CADacomb::Sdf                     sdf;
    std::string                       gpuError;
    std::string                       cpuError;

    CADacomb::Render::GpuSdfToSVOConverter gpuConverter(device);
    CADacomb::CpuSdfToSVOConverter         cpuConverter;

    auto gpuSvo = gpuConverter.convert(sdf, 32, gpuError);
    auto cpuSvo = cpuConverter.convert(sdf, 32, cpuError);

    REQUIRE(gpuSvo != nullptr);
    REQUIRE(cpuSvo != nullptr);
    CHECK(gpuError.empty());

    CHECK(gpuSvo->getVoxel({ 16, 16, 16 }) == true);
    CHECK(gpuSvo->getVoxel({ 0, 0, 0 }) == false);

    size_t mismatchCount = 0;
    for (int z = 0; z < 32; z++)
    {
        for (int y = 0; y < 32; y++)
        {
            for (int x = 0; x < 32; x++)
            {
                if (gpuSvo->getVoxel({ x, y, z }) != cpuSvo->getVoxel({ x, y, z }))
                {
                    mismatchCount++;
                }
            }
        }
    }
    CHECK(mismatchCount == 0);
}
#endif
