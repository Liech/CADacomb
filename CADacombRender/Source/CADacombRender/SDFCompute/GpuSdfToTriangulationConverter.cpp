#include "CADacombRender/SDFCompute/GpuSdfToTriangulationConverter.h"

#include "CADacomb/Core/Util/ProgressBar.h"
#include "CADacomb/Geometry/Volume/Flat/SurfaceNets.h"
#include "CADacombRender/SDFCompute/SdfComputeParams.h"
#include "CADacombRender/SDFCompute/SdfSlangBuilder.h"
#include "Vulcant/Interface/Resource/VulcantBuffer.h"
#include "Vulcant/Interface/Resource/VulcantResource.h"
#include "Vulcant/Interface/Resource/VulcantSet.h"
#include "Vulcant/Interface/VulcantComputeCommand.h"
#include "Vulcant/Interface/VulcantDevice.h"
#include "Vulcant/Interface/VulcantShader.h"

#include <algorithm>
#include <exception>
#include <glm/glm.hpp>
#include <mutex>
#include <sstream>
#include <vector>

namespace CADacomb::Render
{
    GpuSdfToTriangulationConverter::GpuSdfToTriangulationConverter(Vulcant::VulcantDevice& deviceInput)
      : device(deviceInput)
    {
    }

    GpuSdfToTriangulationConverter::~GpuSdfToTriangulationConverter() {}

    std::string GpuSdfToTriangulationConverter::buildGridShaderSource(const CADacomb::Sdf& sdf)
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
[[vk::binding(5, 0)]] RWStructuredBuffer<float> fieldSlice;

[shader("compute")]
[numthreads(8, 8, 1)]
void main(uint3 dispatchThreadId : SV_DispatchThreadID)
{
    uint gridDim = params.counts.x;
    uint zOffset = params.counts.y;
    uint zCount  = params.counts.z;

    uint x  = dispatchThreadId.x;
    uint y  = dispatchThreadId.y;
    uint lz = dispatchThreadId.z;
    if (x >= gridDim || y >= gridDim || lz >= zCount)
    {
        return;
    }

    uint   z      = zOffset + lz;
    float3 p      = params.aabbMin.xyz + float3(float(x), float(y), float(z)) * params.voxelSize.xyz;
    uint   outIdx = (lz * gridDim + y) * gridDim + x;
    fieldSlice[outIdx] = _sampleSdf(p, params.voxelSize.w);
}
)SLANG";
        return out.str();
    }

    std::unique_ptr<CADacomb::Triangulation> GpuSdfToTriangulationConverter::convert(const CADacomb::Sdf& sdf, uint32_t resolution, std::string& outError)
    {
        outError.clear();
        if (resolution < 2u)
        {
            outError = "Resolution must be at least 2.";
            return nullptr;
        }

        const uint64_t   gridDim   = static_cast<uint64_t>(resolution) + 1u;
        const glm::dvec3 origin    = sdf.getAABB().getMin();
        const glm::dvec3 voxelSize = sdf.getAABB().getSize() / static_cast<double>(resolution);

        std::vector<double> field(static_cast<size_t>(gridDim * gridDim * gridDim), 1.0);

        {
            std::lock_guard<std::mutex> deviceLock(SdfSlangBuilder::getComputeMutex());

            std::unique_ptr<Vulcant::VulcantShader> gridShader;
            try
            {
                gridShader = device.createSlangShader(buildGridShaderSource(sdf));
            }
            catch (const std::exception& e)
            {
                outError = e.what();
                return nullptr;
            }

            if (!gridShader)
            {
                outError = "Failed to compile SDF grid compute shader.";
                return nullptr;
            }

            std::vector<float>      numbers;
            std::vector<glm::uvec4> gradientHeaders;
            std::vector<glm::vec4>  gradientStops;
            std::vector<glm::mat4>  childTransforms;
            SdfSlangBuilder::collectInputs(sdf, numbers, gradientHeaders, gradientStops, childTransforms);

            auto paramsUbo             = device.createUniform(1, sizeof(SdfComputeParams));
            auto numbersBuffer         = device.createBuffer(numbers.size(), sizeof(float), false);
            auto gradientHeadersBuffer = device.createBuffer(gradientHeaders.size(), sizeof(glm::uvec4), false);
            auto gradientStopsBuffer   = device.createBuffer(gradientStops.size(), sizeof(glm::vec4), false);
            auto childTransformsBuffer = device.createBuffer(childTransforms.size(), sizeof(glm::mat4), false);

            numbersBuffer->uploadToGPU(numbers.data(), numbers.size(), 0);
            gradientHeadersBuffer->uploadToGPU(gradientHeaders.data(), gradientHeaders.size(), 0);
            gradientStopsBuffer->uploadToGPU(gradientStops.data(), gradientStops.size(), 0);
            childTransformsBuffer->uploadToGPU(childTransforms.data(), childTransforms.size(), 0);

            const size_t sliceSize      = static_cast<size_t>(gridDim * gridDim);
            const size_t maxBatchFloats = 4u * 1024u * 1024u;
            const size_t slicesPerBatch = std::max<size_t>(1u, std::min<size_t>(static_cast<size_t>(gridDim), maxBatchFloats / std::max<size_t>(sliceSize, 1u)));
            const size_t bufferFloats   = sliceSize * slicesPerBatch;

            auto sliceBuffer = device.createBuffer(bufferFloats, sizeof(float), false);

            std::vector<std::vector<std::shared_ptr<Vulcant::VulcantResource>>> sets;
            sets.push_back({ paramsUbo->asResource(),
                             numbersBuffer->asResource(),
                             gradientHeadersBuffer->asResource(),
                             gradientStopsBuffer->asResource(),
                             childTransformsBuffer->asResource(),
                             sliceBuffer->asResource() });
            auto descriptorSet = device.createSet(sets, *gridShader);
            auto computeCmd    = device.createComputeCommand();

            SdfComputeParams params;
            params.aabbMin   = glm::vec4(static_cast<float>(origin.x), static_cast<float>(origin.y), static_cast<float>(origin.z), 0.0f);
            params.voxelSize = glm::vec4(static_cast<float>(voxelSize.x), static_cast<float>(voxelSize.y), static_cast<float>(voxelSize.z), 0.0f);

            std::vector<float> hostSlice(bufferFloats, 1.0f);

            const uint32_t groupsXY = static_cast<uint32_t>((gridDim + 7u) / 8u);
            ProgressBar    evalBar(static_cast<size_t>(gridDim), "Evaluating SDF grid (GPU)");

            size_t zOffset = 0;
            while (zOffset < static_cast<size_t>(gridDim))
            {
                if (evalBar.isCanceled())
                {
                    outError = "Canceled";
                    return nullptr;
                }

                size_t zCount = std::min<size_t>(slicesPerBatch, static_cast<size_t>(gridDim) - zOffset);
                params.counts = glm::uvec4(static_cast<uint32_t>(gridDim), static_cast<uint32_t>(zOffset), static_cast<uint32_t>(zCount), 0u);
                paramsUbo->uploadToGPU(&params, 1, 0);

                computeCmd->wait();
                computeCmd->startRecord();
                computeCmd->add(glm::ivec3(static_cast<int>(groupsXY), static_cast<int>(groupsXY), static_cast<int>(zCount)), *descriptorSet, *gridShader);
                computeCmd->addBarrier(*sliceBuffer);
                computeCmd->endRecord();
                computeCmd->runSync();

                size_t countFloats = zCount * sliceSize;
                sliceBuffer->downloadFromGPU(hostSlice.data(), countFloats, 0);

                size_t destOffset = zOffset * sliceSize;
                for (size_t i = 0; i < countFloats; i++)
                {
                    field[destOffset + i] = static_cast<double>(hostSlice[i]);
                }

                evalBar.addProgress(zCount);
                zOffset += zCount;
            }
        }

        ProgressBar meshBar(1, "Extracting surface mesh");
        auto        result = CADacomb::SurfaceNets::triangulate(field, origin, voxelSize, glm::u64vec3(gridDim, gridDim, gridDim), 0.0);
        meshBar.addProgress(1);
        return result;
    }
}

#ifdef ISTESTPROJECT
#include "Vulcant/VulcantV/VulcantVDevice.h"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("GpuSdfToTriangulationConverter/ConvertsSphereSdfToMesh")
{
    Vulcant::VulcantV::VulcantVDevice                device({}, false);
    CADacomb::Sdf                                    sdf;
    std::string                                      error;
    CADacomb::Render::GpuSdfToTriangulationConverter converter(device);
    auto                                             mesh = converter.convert(sdf, 16, error);

    REQUIRE(mesh != nullptr);
    CHECK(error.empty());
    CHECK(mesh->vertices.size() > 0);
    CHECK(mesh->indices.size() > 0);
}
#endif
