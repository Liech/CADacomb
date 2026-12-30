#include "CADacombRender/SdfRaycastRenderer.h"

#include "CADacomb/Core/Util/AABB3.h"
#include "CADacomb/Geometry/SDF/Sdf.h"
#include "Vulcant/Interface/Graphic/VulcantCullMode.h"
#include "Vulcant/Interface/Graphic/VulcantFrontFace.h"
#include "Vulcant/Interface/Graphic/VulcantGraphicCommand.h"
#include "Vulcant/Interface/Graphic/VulcantGraphicPipeline.h"
#include "Vulcant/Interface/Graphic/VulcantRasterizationConfig.h"
#include "Vulcant/Interface/Resource/VulcantBuffer.h"
#include "Vulcant/Interface/Resource/VulcantImage.h"
#include "Vulcant/Interface/Resource/VulcantResource.h"
#include "Vulcant/Interface/Resource/VulcantSet.h"
#include "Vulcant/Interface/VulcantComputeCommand.h"
#include "Vulcant/Interface/VulcantDevice.h"
#include "Vulcant/Interface/VulcantShader.h"
#include "Vulcant/Toolkit/SceneData.h"

#include <algorithm>
#include <array>
#include <exception>
#include <sstream>
#include <vector>

namespace
{
    struct SdfPruneParamsGpu
    {
        uint32_t jobCount    = 0u;
        float    safetyScale = 1.35f;
        float    pad0        = 0.0f;
        float    pad1        = 0.0f;
    };
}

namespace CADacomb::Render
{
    SdfRaycastRenderer::SdfRaycastRenderer(Vulcant::VulcantDevice& deviceInput)
      : device(deviceInput)
    {
        initializeResources();
    }

    SdfRaycastRenderer::~SdfRaycastRenderer()
    {
        if (pruneCmd)
        {
            pruneCmd->wait();
            pruneCmd.reset();
        }
        if (drawCmd)
        {
            drawCmd->wait();
            drawCmd.reset();
        }
        descriptorSet.reset();
        pipeline.reset();
        gridIndicesBuffer.reset();
        gridCellsBuffer.reset();
        gridHeadersBuffer.reset();
        curveSegmentsBuffer.reset();
        curveHeadersBuffer.reset();
        childTransformsBuffer.reset();
        gradientStopsBuffer.reset();
        gradientHeadersBuffer.reset();
        numbersBuffer.reset();
        raycastParamsUbo.reset();
        sceneDataUbo.reset();
        indirectBuffer.reset();
        proxyVertexBuffer.reset();
        pruneShader.reset();
        fragShader.reset();
        vertShader.reset();
    }

    bool SdfRaycastRenderer::hasAnyCurveData(const CADacomb::Sdf& sdf)
    {
        if (sdf.hasCurveData())
        {
            return true;
        }
        auto binHasCurveData = [](const std::map<std::string, std::pair<std::shared_ptr<CADacomb::Sdf>, glm::dmat4>>& bin) -> bool
        {
            for (const auto& [childName, childEntry] : bin)
            {
                if (childEntry.first && hasAnyCurveData(*childEntry.first))
                {
                    return true;
                }
            }
            return false;
        };
        return binHasCurveData(sdf.getAddChildren()) || binHasCurveData(sdf.getSubtractChildren()) || binHasCurveData(sdf.getIntersectChildren());
    }

    std::string SdfRaycastRenderer::buildVertexShaderSource()
    {
        return R"SLANG(
struct SceneUniform { float4x4 viewMatrix; float4x4 projectionMatrix; float4x4 invProjectionMatrix; float4x4 invViewMatrix; float4 cameraPos; float2 resolution; float nearPlane; float farPlane; };
struct SdfRaycastParams { float4x4 modelMatrix; float4x4 invModelMatrix; float4x4 normalMatrix; float4 aabbMin; float4 aabbSize; float4 baseColor; uint maxSteps; float hitEpsilon; float stepScale; float normalEpsilon; float ambientStrength; float pad0; uint maskMode; float pad2; };
struct VertexInput { float3 unitPosition : POSITION; };
struct VertexOutput { float4 position : SV_Position; };
[[vk::binding(0, 0)]] ConstantBuffer<SceneUniform> scene;
[[vk::binding(1, 0)]] ConstantBuffer<SdfRaycastParams> raycastParams;
[shader("vertex")]
VertexOutput main(VertexInput input)
{
    VertexOutput output;
    float3 localPos = raycastParams.aabbMin.xyz + input.unitPosition * raycastParams.aabbSize.xyz;
    float4 worldPos = mul(raycastParams.modelMatrix, float4(localPos, 1.0));
    output.position = mul(scene.projectionMatrix, mul(scene.viewMatrix, worldPos));
    return output;
}
)SLANG";
    }

    std::string SdfRaycastRenderer::buildFragmentShaderSource(const CADacomb::Sdf& sdf)
    {
        std::ostringstream out;
        out << SdfSlangBuilder::emitSlangSdfModule(sdf, 2u);
        out << R"SLANG(
struct SceneUniform
{
    float4x4 viewMatrix;
    float4x4 projectionMatrix;
    float4x4 invProjectionMatrix;
    float4x4 invViewMatrix;
    float4   cameraPos;
    float2   resolution;
    float    nearPlane;
    float    farPlane;
};

struct SdfRaycastParams
{
    float4x4 modelMatrix;
    float4x4 invModelMatrix;
    float4x4 normalMatrix;
    float4   aabbMin;
    float4   aabbSize;
    float4   baseColor;
    uint     maxSteps;
    float    hitEpsilon;
    float    stepScale;
    float    normalEpsilon;
    float    ambientStrength;
    float    pad0;
    uint     maskMode;
    float    pad2;
};

struct FragmentInput
{
    float4 position : SV_Position;
};

struct FragmentOutput
{
    float4 color  : SV_Target0;
    float4 normal : SV_Target1;
    float  depth  : SV_Depth;
};

[[vk::binding(0, 0)]] ConstantBuffer<SceneUniform>     scene;
[[vk::binding(1, 0)]] ConstantBuffer<SdfRaycastParams> raycastParams;

float sampleSdf(float3 p)
{
    return _sampleSdf(p, raycastParams.pad0);
}

float3 estimateNormal(float3 p, float eps)
{
    const float2 k = float2(1.0, -1.0);
    return normalize(
        k.xyy * sampleSdf(p + k.xyy * eps) +
        k.yyx * sampleSdf(p + k.yyx * eps) +
        k.yxy * sampleSdf(p + k.yxy * eps) +
        k.xxx * sampleSdf(p + k.xxx * eps));
}

bool intersectAABB(float3 ro, float3 rd, float3 bmin, float3 bmax, out float tNear, out float tFar)
{
    float3 invDir = 1.0 / rd;
    float3 t0 = (bmin - ro) * invDir;
    float3 t1 = (bmax - ro) * invDir;
    float3 tsmaller = min(t0, t1);
    float3 tbigger  = max(t0, t1);
    tNear = max(max(tsmaller.x, tsmaller.y), tsmaller.z);
    tFar  = min(min(tbigger.x, tbigger.y), tbigger.z);
    return tFar >= max(tNear, 0.0);
}

[shader("fragment")]
FragmentOutput main(FragmentInput input)
{
    float2 ndc = (input.position.xy / max(scene.resolution, float2(1.0))) * 2.0 - 1.0;

    float4 nearView = mul(scene.invProjectionMatrix, float4(ndc, 0.0, 1.0));
    nearView /= nearView.w;
    float4 farView = mul(scene.invProjectionMatrix, float4(ndc, 1.0, 1.0));
    farView /= farView.w;

    float3 worldOrigin = mul(scene.invViewMatrix, float4(nearView.xyz, 1.0)).xyz;
    float3 worldFar    = mul(scene.invViewMatrix, float4(farView.xyz, 1.0)).xyz;
    float3 worldDir    = normalize(worldFar - worldOrigin);

    float3 localOrigin = mul(raycastParams.invModelMatrix, float4(worldOrigin, 1.0)).xyz;
    float3 localFar    = mul(raycastParams.invModelMatrix, float4(worldOrigin + worldDir, 1.0)).xyz;
    float3 localDelta  = localFar - localOrigin;
    float  localPerW   = length(localDelta);
    float3 localDir    = localDelta / max(localPerW, 1e-6);

    float3 bmin = raycastParams.aabbMin.xyz;
    float3 bmax = bmin + raycastParams.aabbSize.xyz;

    float tNear;
    float tFar;
    if (!intersectAABB(localOrigin, localDir, bmin, bmax, tNear, tFar))
    {
        discard;
    }

    float projY        = max(abs(scene.projectionMatrix[1][1]), 1e-4);
    float resY         = max(scene.resolution.y, 1.0);
    float halfPixScale = (1.0 / (projY * resY)) * localPerW;
    bool  isOrtho      = (abs(scene.projectionMatrix[3][3] - 1.0) < 1e-4) && (abs(scene.projectionMatrix[2][3]) < 1e-4);

    float  t              = max(tNear, 0.0);
    bool   hit            = false;
    float3 hitLocal       = float3(0.0);
    float  hitEps         = raycastParams.hitEpsilon;
    float  omega          = 1.4;
    float  previousRadius = 0.0;
    float  stepLength     = 0.0;

    for (uint step = 0; step < raycastParams.maxSteps && t <= tFar; step++)
    {
        float3 p = localOrigin + localDir * t;
        float  d = sampleSdf(p);
        float  r = d * raycastParams.stepScale;

        if (stepLength > 0.0 && omega > 1.0 && (previousRadius + r) < stepLength)
        {
            t              = t - stepLength + previousRadius;
            previousRadius = 0.0;
            stepLength     = 0.0;
            omega          = 1.0;
            continue;
        }

        float eps = max(raycastParams.hitEpsilon, isOrtho ? halfPixScale : (t * halfPixScale));
        if (d <= eps)
        {
            hit      = true;
            hitLocal = p;
            hitEps   = eps;
            break;
        }

        previousRadius = max(r, eps);
        stepLength     = previousRadius * omega;
        if (omega > 1.0 && (t + stepLength) > tFar && (t + previousRadius) <= tFar)
        {
            stepLength = previousRadius;
            omega      = 1.0;
        }
        t += stepLength;
    }

    if (!hit)
    {
        discard;
    }

    if (raycastParams.maskMode != 0u)
    {
        FragmentOutput maskOutput;
        maskOutput.color  = float4(1.0, 1.0, 1.0, 1.0);
        maskOutput.normal = float4(0.0, 0.0, 0.0, 0.0);
        maskOutput.depth  = 0.0;
        return maskOutput;
    }

    float3 normalLocal = estimateNormal(hitLocal, max(raycastParams.normalEpsilon, hitEps * 0.5));
    float3 hitWorld    = mul(raycastParams.modelMatrix, float4(hitLocal, 1.0)).xyz;
    float3 normalWorld = normalize(mul((float3x3)raycastParams.normalMatrix, normalLocal));
    float3 normalView  = normalize(mul((float3x3)scene.viewMatrix, normalWorld));

    float3 lightDir = normalize(float3(0.4, 0.7, 0.6));
    float  ndotl    = max(dot(normalView, lightDir), 0.0);
    float  ambient  = clamp(raycastParams.ambientStrength, 0.0, 1.0);
    float3 color    = raycastParams.baseColor.rgb * (ambient + (1.0 - ambient) * ndotl);

    float4 clipPos = mul(scene.projectionMatrix, mul(scene.viewMatrix, float4(hitWorld, 1.0)));

    float depthValue = clipPos.z / clipPos.w;

    FragmentOutput output;
    output.color  = float4(color, 1.0);
    output.normal = float4(normalView * 0.5 + 0.5, depthValue);
    output.depth  = depthValue;
    return output;
}
)SLANG";
        return out.str();
    }

    void SdfRaycastRenderer::initializeResources()
    {
        sceneDataUbo          = device.createUniform(1, sizeof(Vulcant::Toolkit::SceneData));
        raycastParamsUbo      = device.createUniform(1, sizeof(SdfRaycastParams));
        indirectBuffer        = device.createIndirectBuffer(1, sizeof(uint32_t) * 4);
        numbersBuffer         = device.createBuffer(1, sizeof(float), false);
        gradientHeadersBuffer = device.createBuffer(1, sizeof(glm::uvec4), false);
        gradientStopsBuffer   = device.createBuffer(1, sizeof(glm::vec4), false);
        childTransformsBuffer = device.createBuffer(1, sizeof(SdfGpuChildData), false);
        curveHeadersBuffer    = device.createBuffer(1, sizeof(SdfGpuCurveHeader), false);
        curveSegmentsBuffer   = device.createBuffer(1, sizeof(SdfGpuCurveSegment), false);
        gridHeadersBuffer     = device.createBuffer(1, sizeof(SdfGpuGridHeader), false);
        gridCellsBuffer       = device.createBuffer(1, sizeof(SdfGpuGridCell), false);
        gridIndicesBuffer     = device.createBuffer(1, sizeof(uint32_t), false);
        numbersCapacity       = 1;
        gradientHeaderCap     = 1;
        gradientStopCap       = 1;
        childTransformCap     = 1;
        curveHeaderCap        = 1;
        curveSegmentCap       = 1;
        gridHeaderCap         = 1;
        gridCellCap           = 1;
        gridIndexCap          = 1;

        float              zero = 0.0f;
        glm::uvec4         zeroHeader(0u, 0u, 0u, 0u);
        glm::vec4          zeroStop(0.0f, 0.0f, 0.0f, 0.0f);
        SdfGpuChildData    defaultChild;
        SdfGpuCurveHeader  zeroCurve;
        SdfGpuCurveSegment zeroSeg;
        SdfGpuGridHeader   zeroGridHeader;
        SdfGpuGridCell     zeroGridCell;
        uint32_t           zeroIndex = 0u;

        numbersBuffer->uploadToGPU(&zero, 1, 0);
        gradientHeadersBuffer->uploadToGPU(&zeroHeader, 1, 0);
        gradientStopsBuffer->uploadToGPU(&zeroStop, 1, 0);
        childTransformsBuffer->uploadToGPU(&defaultChild, 1, 0);
        curveHeadersBuffer->uploadToGPU(&zeroCurve, 1, 0);
        curveSegmentsBuffer->uploadToGPU(&zeroSeg, 1, 0);
        gridHeadersBuffer->uploadToGPU(&zeroGridHeader, 1, 0);
        gridCellsBuffer->uploadToGPU(&zeroGridCell, 1, 0);
        gridIndicesBuffer->uploadToGPU(&zeroIndex, 1, 0);

        const std::array<glm::vec3, 36> cubeVertices = {
            glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.0f, 0.0f), glm::vec3(1.0f, 1.0f, 0.0f), glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(1.0f, 1.0f, 0.0f), glm::vec3(1.0f, 0.0f, 0.0f),

            glm::vec3(0.0f, 0.0f, 1.0f), glm::vec3(1.0f, 1.0f, 1.0f), glm::vec3(0.0f, 1.0f, 1.0f), glm::vec3(0.0f, 0.0f, 1.0f), glm::vec3(1.0f, 0.0f, 1.0f), glm::vec3(1.0f, 1.0f, 1.0f),

            glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, 1.0f), glm::vec3(0.0f, 1.0f, 1.0f), glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.0f, 1.0f), glm::vec3(0.0f, 1.0f, 0.0f),

            glm::vec3(1.0f, 0.0f, 0.0f), glm::vec3(1.0f, 1.0f, 1.0f), glm::vec3(1.0f, 0.0f, 1.0f), glm::vec3(1.0f, 0.0f, 0.0f), glm::vec3(1.0f, 1.0f, 0.0f), glm::vec3(1.0f, 1.0f, 1.0f),

            glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(1.0f, 0.0f, 1.0f), glm::vec3(0.0f, 0.0f, 1.0f), glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(1.0f, 0.0f, 0.0f), glm::vec3(1.0f, 0.0f, 1.0f),

            glm::vec3(0.0f, 1.0f, 0.0f), glm::vec3(0.0f, 1.0f, 1.0f), glm::vec3(1.0f, 1.0f, 1.0f), glm::vec3(0.0f, 1.0f, 0.0f), glm::vec3(1.0f, 1.0f, 1.0f), glm::vec3(1.0f, 1.0f, 0.0f)
        };

        proxyVertexBuffer = device.createVertexBuffer(cubeVertices.size(), sizeof(glm::vec3), false);
        proxyVertexBuffer->uploadToGPU(cubeVertices.data(), cubeVertices.size(), 0);

        uint32_t indirectCmd[4] = { 36u, 1u, 0u, 0u };
        indirectBuffer->uploadToGPU(indirectCmd, 1);

        vertShader = device.createSlangShader(buildVertexShaderSource());
        drawCmd    = device.createGraphicCommand();
        pruneCmd   = device.createComputeCommand();
    }

    bool SdfRaycastRenderer::setSdf(const CADacomb::Sdf& sdf, std::string& outError)
    {
        outError.clear();
        std::string fragSource = buildFragmentShaderSource(sdf);
        if (fragSource == lastFragmentShaderSource)
        {
            if (!fragShader)
            {
                return false;
            }
            updateInputs(sdf);
            return true;
        }

        try
        {
            auto compiled = device.createSlangShader(fragSource);
            if (!compiled)
            {
                if (drawCmd)
                {
                    drawCmd->wait();
                }
                invalidatePipeline();
                fragShader.reset();
                pruneShader.reset();
                lastFragmentShaderSource = std::move(fragSource);
                outError                 = "Failed to compile SDF Slang fragment shader.";
                return false;
            }

            std::unique_ptr<Vulcant::VulcantShader> compiledPrune;
            if (hasAnyCurveData(sdf))
            {
                compiledPrune = device.createSlangShader(SdfSlangBuilder::emitSlangGridPruneShader(sdf));
            }

            if (drawCmd)
            {
                drawCmd->wait();
            }
            if (pruneCmd)
            {
                pruneCmd->wait();
            }
            invalidatePipeline();
            fragShader               = std::move(compiled);
            pruneShader              = std::move(compiledPrune);
            lastFragmentShaderSource = std::move(fragSource);
            updateInputs(sdf);
            return true;
        }
        catch (const std::exception& e)
        {
            if (drawCmd)
            {
                drawCmd->wait();
            }
            invalidatePipeline();
            fragShader.reset();
            pruneShader.reset();
            lastFragmentShaderSource = std::move(fragSource);
            outError                 = e.what();
            return false;
        }
    }

    void SdfRaycastRenderer::uploadGpuInputs(const SdfGpuInputs& gpuInputs)
    {
        bool bufferRecreated = false;
        auto ensureBuffer    = [&](std::unique_ptr<Vulcant::VulcantBuffer>& buf, size_t& cap, size_t needed, size_t elemSize)
        {
            if (needed > cap || !buf)
            {
                if (drawCmd)
                {
                    drawCmd->wait();
                }
                if (pruneCmd)
                {
                    pruneCmd->wait();
                }
                buf             = device.createBuffer(needed, elemSize, false);
                cap             = needed;
                bufferRecreated = true;
            }
        };

        ensureBuffer(numbersBuffer, numbersCapacity, gpuInputs.numbers.size(), sizeof(float));
        ensureBuffer(gradientHeadersBuffer, gradientHeaderCap, gpuInputs.gradientHeaders.size(), sizeof(glm::uvec4));
        ensureBuffer(gradientStopsBuffer, gradientStopCap, gpuInputs.gradientStops.size(), sizeof(glm::vec4));
        ensureBuffer(childTransformsBuffer, childTransformCap, gpuInputs.childTransforms.size(), sizeof(SdfGpuChildData));
        ensureBuffer(curveHeadersBuffer, curveHeaderCap, gpuInputs.curveHeaders.size(), sizeof(SdfGpuCurveHeader));
        ensureBuffer(curveSegmentsBuffer, curveSegmentCap, gpuInputs.curveSegments.size(), sizeof(SdfGpuCurveSegment));
        ensureBuffer(gridHeadersBuffer, gridHeaderCap, gpuInputs.gridHeaders.size(), sizeof(SdfGpuGridHeader));
        ensureBuffer(gridCellsBuffer, gridCellCap, gpuInputs.gridCells.size(), sizeof(SdfGpuGridCell));
        ensureBuffer(gridIndicesBuffer, gridIndexCap, gpuInputs.gridIndices.size(), sizeof(uint32_t));

        numbersBuffer->uploadToGPU(gpuInputs.numbers.data(), gpuInputs.numbers.size(), 0);
        gradientHeadersBuffer->uploadToGPU(gpuInputs.gradientHeaders.data(), gpuInputs.gradientHeaders.size(), 0);
        gradientStopsBuffer->uploadToGPU(gpuInputs.gradientStops.data(), gpuInputs.gradientStops.size(), 0);
        childTransformsBuffer->uploadToGPU(gpuInputs.childTransforms.data(), gpuInputs.childTransforms.size(), 0);
        curveHeadersBuffer->uploadToGPU(gpuInputs.curveHeaders.data(), gpuInputs.curveHeaders.size(), 0);
        curveSegmentsBuffer->uploadToGPU(gpuInputs.curveSegments.data(), gpuInputs.curveSegments.size(), 0);
        gridHeadersBuffer->uploadToGPU(gpuInputs.gridHeaders.data(), gpuInputs.gridHeaders.size(), 0);
        gridCellsBuffer->uploadToGPU(gpuInputs.gridCells.data(), gpuInputs.gridCells.size(), 0);
        gridIndicesBuffer->uploadToGPU(gpuInputs.gridIndices.data(), gpuInputs.gridIndices.size(), 0);

        if (bufferRecreated)
        {
            descriptorSet.reset();
        }
    }

    void SdfRaycastRenderer::pruneCurveGridsOnGpu(SdfGpuInputs& gpuInputs)
    {
        if (!pruneShader || !pruneCmd || gpuInputs.cpuGrids.empty())
        {
            return;
        }

        std::vector<glm::uvec4> jobs;
        for (size_t s = 0; s < gpuInputs.cpuGrids.size(); s++)
        {
            const CADacomb::SdfCurveGrid& grid = gpuInputs.cpuGrids[s];
            if (grid.dim.x == 0u)
            {
                continue;
            }
            uint32_t curveBase = gpuInputs.curveSetCurveOffsets[s];
            for (size_t cellIdx = 0; cellIdx < grid.cells.size(); cellIdx++)
            {
                const CADacomb::SdfCurveGridCell& c = grid.cells[cellIdx];
                for (uint32_t k = 0u; k < c.curveCount; k++)
                {
                    uint32_t localCurveIdx = grid.curveIndices[c.listOffset + k];
                    jobs.emplace_back(static_cast<uint32_t>(s), static_cast<uint32_t>(cellIdx), curveBase + localCurveIdx, 0u);
                }
            }
        }

        if (jobs.empty())
        {
            return;
        }

        constexpr uint32_t maxBatch = 262144u;
        uint32_t           batchCap = static_cast<uint32_t>(std::min<size_t>(jobs.size(), maxBatch));

        auto pruneParamsUbo = device.createUniform(1, sizeof(SdfPruneParamsGpu));
        auto jobsBuffer     = device.createBuffer(batchCap, sizeof(glm::uvec4), false);
        auto keepBuffer     = device.createBuffer(batchCap, sizeof(uint32_t), false);

        std::vector<std::vector<std::shared_ptr<Vulcant::VulcantResource>>> sets;
        sets.push_back({ pruneParamsUbo->asResource(),
                         numbersBuffer->asResource(),
                         gradientHeadersBuffer->asResource(),
                         gradientStopsBuffer->asResource(),
                         childTransformsBuffer->asResource(),
                         curveHeadersBuffer->asResource(),
                         curveSegmentsBuffer->asResource(),
                         gridHeadersBuffer->asResource(),
                         gridCellsBuffer->asResource(),
                         gridIndicesBuffer->asResource(),
                         jobsBuffer->asResource(),
                         keepBuffer->asResource() });
        auto pruneSet = device.createSet(sets, *pruneShader);

        std::vector<uint32_t> keepFlags(jobs.size(), 1u);
        size_t                processed = 0;
        while (processed < jobs.size())
        {
            uint32_t          batchCount = static_cast<uint32_t>(std::min<size_t>(batchCap, jobs.size() - processed));
            SdfPruneParamsGpu params;
            params.jobCount    = batchCount;
            params.safetyScale = 2.2f;
            pruneParamsUbo->uploadToGPU(&params, 1, 0);
            jobsBuffer->uploadToGPU(jobs.data() + processed, batchCount, 0);

            uint32_t groupsX = (batchCount + 63u) / 64u;
            pruneCmd->wait();
            pruneCmd->startRecord();
            pruneCmd->add(glm::ivec3(static_cast<int>(groupsX), 1, 1), *pruneSet, *pruneShader);
            pruneCmd->addBarrier(*keepBuffer);
            pruneCmd->endRecord();
            pruneCmd->runSync();

            keepBuffer->downloadFromGPU(keepFlags.data() + processed, batchCount, 0);
            processed += batchCount;
        }

        size_t flagCursor = 0;
        for (size_t s = 0; s < gpuInputs.cpuGrids.size(); s++)
        {
            CADacomb::SdfCurveGrid& grid = gpuInputs.cpuGrids[s];
            if (grid.dim.x == 0u)
            {
                continue;
            }
            std::vector<uint32_t> newIndices;
            newIndices.reserve(grid.curveIndices.size());
            for (CADacomb::SdfCurveGridCell& c : grid.cells)
            {
                uint32_t oldOffset = c.listOffset;
                uint32_t oldCount  = c.curveCount;
                c.listOffset       = static_cast<uint32_t>(newIndices.size());
                uint32_t newCount  = 0u;
                for (uint32_t k = 0u; k < oldCount; k++)
                {
                    if (keepFlags[flagCursor++] != 0u)
                    {
                        newIndices.push_back(grid.curveIndices[oldOffset + k]);
                        newCount++;
                    }
                }
                c.curveCount = newCount;
            }
            grid.curveIndices = std::move(newIndices);
            CADacomb::SdfCurveData::recomputeEmptyDistances(grid);
        }

        SdfSlangBuilder::rebuildGridBuffersFromCpuGrids(gpuInputs);
    }

    void SdfRaycastRenderer::updateInputs(const CADacomb::Sdf& sdf)
    {
        SdfGpuInputs gpuInputs;
        SdfSlangBuilder::collectInputs(sdf, gpuInputs, 24u);

        uploadGpuInputs(gpuInputs);
        if (pruneShader && !gpuInputs.cpuGrids.empty())
        {
            pruneCurveGridsOnGpu(gpuInputs);
            uploadGpuInputs(gpuInputs);
        }

        activeGridIndexCount = 0;
        for (const CADacomb::SdfCurveGrid& grid : gpuInputs.cpuGrids)
        {
            activeGridIndexCount += grid.curveIndices.size();
        }
    }

    bool SdfRaycastRenderer::isReady() const
    {
        return vertShader != nullptr && fragShader != nullptr;
    }

    size_t SdfRaycastRenderer::getActiveGridIndexCount() const
    {
        return activeGridIndexCount;
    }

    void SdfRaycastRenderer::invalidatePipeline()
    {
        descriptorSet.reset();
        maskPipeline.reset();
        pipeline.reset();
        lastMaskTarget     = nullptr;
        lastMaskResolution = { 0, 0 };
    }

    void SdfRaycastRenderer::ensurePipeline(std::unique_ptr<Vulcant::VulcantGraphicPipeline>& targetPipeline,
                                            const std::vector<Vulcant::VulcantImage*>&        colorAttachments,
                                            Vulcant::VulcantImage*                            depthAttachment,
                                            bool                                              flipWinding)
    {
        if (!targetPipeline)
        {
            std::vector<Vulcant::VulcantShader*> shaders = { fragShader.get(), vertShader.get() };
            Vulcant::VulcantRasterizationConfig  rasterConfig;
            rasterConfig.setFrontFace(flipWinding ? Vulcant::VulcantFrontFace::Clockwise : Vulcant::VulcantFrontFace::CounterClockwise);
            rasterConfig.setCullMode(Vulcant::VulcantCullMode::Front);
            rasterConfig.setClear(false);
            targetPipeline = device.createVulcanGraphicPipeline(shaders, colorAttachments, depthAttachment, nullptr, rasterConfig);
        }

        if (!descriptorSet)
        {
            std::vector<std::vector<std::shared_ptr<Vulcant::VulcantResource>>> sets;
            sets.push_back({ sceneDataUbo->asResource(),
                             raycastParamsUbo->asResource(),
                             numbersBuffer->asResource(),
                             gradientHeadersBuffer->asResource(),
                             gradientStopsBuffer->asResource(),
                             childTransformsBuffer->asResource(),
                             curveHeadersBuffer->asResource(),
                             curveSegmentsBuffer->asResource(),
                             gridHeadersBuffer->asResource(),
                             gridCellsBuffer->asResource(),
                             gridIndicesBuffer->asResource() });
            descriptorSet = device.createSet(sets, *fragShader);
        }
    }

    void SdfRaycastRenderer::drawPass(Vulcant::VulcantGraphicPipeline&   targetPipeline,
                                      const glm::ivec2&                  targetRes,
                                      const Vulcant::Toolkit::SceneData& worldSceneData,
                                      const CADacomb::AABB3&             volumeBounds,
                                      const glm::dmat4&                  transformation,
                                      const glm::vec3&                   baseColor,
                                      uint32_t                           maxSteps,
                                      float                              hitEpsilon,
                                      float                              stepScale,
                                      float                              normalEpsilon,
                                      float                              ambientStrength,
                                      uint32_t                           maskMode)
    {
        sceneDataUbo->uploadToGPU(&worldSceneData, 1);
        raycastParams.setTransformation(transformation);
        raycastParams.aabbMin         = glm::vec4(glm::vec3(volumeBounds.getMin()), 0.0f);
        raycastParams.aabbSize        = glm::vec4(glm::vec3(volumeBounds.getSize()), 0.0f);
        raycastParams.baseColor       = glm::vec4(baseColor, 1.0f);
        raycastParams.maxSteps        = maxSteps;
        raycastParams.hitEpsilon      = hitEpsilon;
        raycastParams.stepScale       = stepScale;
        raycastParams.normalEpsilon   = normalEpsilon;
        raycastParams.ambientStrength = ambientStrength;
        raycastParams.maskMode        = maskMode;
        raycastParamsUbo->uploadToGPU(&raycastParams, 1);

        drawCmd->wait();
        drawCmd->startRecord();
        drawCmd->beginRendering(targetPipeline);
        drawCmd->setViewportAndScissor(glm::uvec2(targetRes.x, targetRes.y));
        drawCmd->drawIndirect(*indirectBuffer, descriptorSet.get(), proxyVertexBuffer.get());
        drawCmd->endRendering();
        drawCmd->endRecord();
        drawCmd->runAsync();
        drawCmd->wait();
    }

    void SdfRaycastRenderer::render(Vulcant::VulcantImage&             colorTarget,
                                    Vulcant::VulcantImage&             normalTarget,
                                    Vulcant::VulcantImage&             depthTarget,
                                    const Vulcant::Toolkit::SceneData& worldSceneData,
                                    const CADacomb::AABB3&             volumeBounds,
                                    const glm::dmat4&                  transformation,
                                    const glm::vec3&                   baseColor,
                                    uint32_t                           maxSteps,
                                    float                              hitEpsilon,
                                    float                              stepScale,
                                    float                              normalEpsilon,
                                    float                              ambientStrength)
    {
        glm::ivec2 targetRes = colorTarget.getResolution();
        if (!isReady() || targetRes.x <= 0 || targetRes.y <= 0)
        {
            return;
        }
        bool flipWinding = (glm::determinant(glm::mat3(transformation)) * worldSceneData.projectionMatrix[1][1]) > 0.0f;
        if (targetRes != lastResolution || &colorTarget != lastColorTarget || flipWinding != lastFlipWinding)
        {
            lastResolution  = targetRes;
            lastColorTarget = &colorTarget;
            lastFlipWinding = flipWinding;
            if (drawCmd)
            {
                drawCmd->wait();
            }
            pipeline.reset();
        }
        ensurePipeline(pipeline, { &colorTarget, &normalTarget }, &depthTarget, flipWinding);
        drawPass(*pipeline, targetRes, worldSceneData, volumeBounds, transformation, baseColor, maxSteps, hitEpsilon, stepScale, normalEpsilon, ambientStrength, 0u);
    }

    void SdfRaycastRenderer::renderSelectionMask(Vulcant::VulcantImage&             maskTarget,
                                                 const Vulcant::Toolkit::SceneData& worldSceneData,
                                                 const CADacomb::AABB3&             volumeBounds,
                                                 const glm::dmat4&                  transformation,
                                                 uint32_t                           maxSteps,
                                                 float                              hitEpsilon,
                                                 float                              stepScale,
                                                 float                              normalEpsilon)
    {
        glm::ivec2 targetRes = maskTarget.getResolution();
        if (!isReady() || targetRes.x <= 0 || targetRes.y <= 0)
        {
            return;
        }
        bool flipWinding = (glm::determinant(glm::mat3(transformation)) * worldSceneData.projectionMatrix[1][1]) > 0.0f;
        if (targetRes != lastMaskResolution || &maskTarget != lastMaskTarget || flipWinding != lastMaskFlipWinding)
        {
            lastMaskResolution  = targetRes;
            lastMaskTarget      = &maskTarget;
            lastMaskFlipWinding = flipWinding;
            if (drawCmd)
            {
                drawCmd->wait();
            }
            maskPipeline.reset();
        }
        ensurePipeline(maskPipeline, { &maskTarget }, nullptr, flipWinding);
        drawPass(*maskPipeline, targetRes, worldSceneData, volumeBounds, transformation, glm::vec3(1.0f), maxSteps, hitEpsilon, stepScale, normalEpsilon, 1.0f, 1u);
    }
}

#ifdef ISTESTPROJECT
#include "Vulcant/VulcantV/VulcantVDevice.h"
#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

namespace CADacomb::Render
{
    namespace
    {
        Vulcant::Toolkit::SceneData makeTestSceneData(const glm::vec3& camPos, uint32_t res)
        {
            glm::mat4 view = glm::lookAt(camPos, glm::vec3(0.0f), glm::vec3(0.0f, 1.0f, 0.0f));
            glm::mat4 proj = glm::perspective(glm::radians(45.0f), 1.0f, 0.05f, 100.0f);
            proj[1][1] *= -1.0f;
            Vulcant::Toolkit::SceneData s{};
            s.viewMatrix          = view;
            s.projectionMatrix    = proj;
            s.invProjectionMatrix = glm::inverse(proj);
            s.invViewMatrix       = glm::inverse(view);
            s.cameraPos           = glm::vec4(camPos, 1.0f);
            s.resolution          = glm::vec2(static_cast<float>(res), static_cast<float>(res));
            s.nearPlane           = 0.05f;
            s.farPlane            = 100.0f;
            return s;
        }

        void clearTestTargets(Vulcant::VulcantDevice& device, Vulcant::VulcantImage& color, Vulcant::VulcantImage& normal, Vulcant::VulcantImage& depth)
        {
            auto clearVert = device.createSlangShader("[shader(\"vertex\")] float4 main(uint id : SV_VertexID) : SV_Position { return float4(0.0, 0.0, 0.0, 1.0); }");
            auto clearFrag = device.createSlangShader(
              "struct O { float4 c : SV_Target0; float4 n : SV_Target1; }; [shader(\"fragment\")] O main() { O o; o.c = float4(0.0); o.n = float4(0.0, 0.0, 0.0, 1.0); return o; }");
            Vulcant::VulcantRasterizationConfig cfg;
            cfg.setClear(true);
            auto pipe = device.createVulcanGraphicPipeline({ clearFrag.get(), clearVert.get() }, { &color, &normal }, &depth, nullptr, cfg);
            auto cmd  = device.createGraphicCommand();
            cmd->startRecord();
            cmd->setClearColor(glm::vec4(0.0f));
            cmd->beginRendering(*pipe);
            cmd->endRendering();
            cmd->endRecord();
            cmd->runAsync();
            cmd->wait();
        }
    }

    TEST_CASE("SdfRaycastRenderer/RendersSphereFromOutsideAndInsideAABB")
    {
        Vulcant::VulcantV::VulcantVDevice device({}, false);
        SdfRaycastRenderer                renderer(device);
        CADacomb::Sdf                     sdf;
        std::string                       error;
        REQUIRE(renderer.setSdf(sdf, error));
        CHECK(error.empty());
        REQUIRE(renderer.isReady());

        constexpr uint32_t res          = 32u;
        auto               colorTarget  = device.createImage(res, res, 1, Vulcant::VulcantImageFormat::R8G8B8A8_UNORM);
        auto               normalTarget = device.createImage(res, res, 1, Vulcant::VulcantImageFormat::R8G8B8A8_UNORM);
        auto               depthTarget  = device.createImage(res, res, 1, Vulcant::VulcantImageFormat::D32_SFLOAT);

        auto renderAndCheckCenter = [&](const glm::vec3& camPos, const glm::dmat4& modelMat, bool expectCornerMiss)
        {
            clearTestTargets(device, *colorTarget, *normalTarget, *depthTarget);
            renderer.render(*colorTarget, *normalTarget, *depthTarget, makeTestSceneData(camPos, res), sdf.getAABB(), modelMat, glm::vec3(0.8f));
            std::vector<uint8_t> pixels    = colorTarget->readPixelsRgba8();
            size_t               centerIdx = (static_cast<size_t>(res / 2u) * res + (res / 2u)) * 4u;
            CHECK(pixels[centerIdx + 3u] == 255u);
            CHECK(pixels[centerIdx + 0u] > 0u);
            if (expectCornerMiss)
            {
                CHECK(pixels[3u] == 0u);
            }
        };

        renderAndCheckCenter(glm::vec3(0.0f, 0.0f, 3.0f), glm::dmat4(1.0), true);
        renderAndCheckCenter(glm::vec3(0.0f, 0.0f, 0.85f), glm::dmat4(1.0), false);
        renderAndCheckCenter(glm::vec3(0.0f, 0.0f, 3.0f), glm::scale(glm::dmat4(1.0), glm::dvec3(-1.0, 1.0, 1.0)), true);
    }

    TEST_CASE("SdfRaycastRenderer/RendersCurveSdfWithGpuGridPruning")
    {
        Vulcant::VulcantV::VulcantVDevice device({}, false);
        SdfRaycastRenderer                renderer(device);

        CADacomb::SdfCurveData curveData;
        curveData.setPadding(1.5);
        curveData.setSmoothBlend(0.0);
        curveData.setUserExpression("float d = 10.0;\nif (curveIndex < 0.5)\n{\n    d = curveDistance - 0.3;\n}\noutput[0] = d;");

        CADacomb::SdfCurveEntry c0;
        c0.length      = 1.0;
        c0.globalStart = 0.0;
        c0.frames      = {
            { glm::dvec3(0.0, -0.5, 0.0), glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 1.0), 0.0 },
            { glm::dvec3(0.0,  0.5, 0.0), glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 1.0), 1.0 }
        };
        CADacomb::SdfCurveEntry c1;
        c1.length      = 1.0;
        c1.globalStart = 1.0;
        c1.frames      = {
            { glm::dvec3(0.0, 0.5, 0.0), glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 1.0), 0.0 },
            { glm::dvec3(0.0, 1.5, 0.0), glm::dvec3(1.0, 0.0, 0.0), glm::dvec3(0.0, 0.0, 1.0), 1.0 }
        };
        curveData.setCurves({ c0, c1 });
        curveData.setTotalLength(2.0);

        CADacomb::SdfCurveGrid unprunedGrid = curveData.buildCullingGrid(24u);

        CADacomb::Formula formula;
        formula.setName("curveSdfFormula");
        formula.setInputCount(3);
        formula.setOutputCount(1);
        CADacomb::Sdf sdf(formula, CADacomb::AABB3(glm::dvec3(-2.0), glm::dvec3(2.0, 3.0, 2.0)));
        sdf.setCurveData(curveData);

        std::string error;
        REQUIRE(renderer.setSdf(sdf, error));
        CHECK(error.empty());
        REQUIRE(renderer.isReady());
        CHECK(renderer.getActiveGridIndexCount() > 0u);
        CHECK(renderer.getActiveGridIndexCount() < unprunedGrid.curveIndices.size() / 2u);

        constexpr uint32_t res          = 32u;
        auto               colorTarget  = device.createImage(res, res, 1, Vulcant::VulcantImageFormat::R8G8B8A8_UNORM);
        auto               normalTarget = device.createImage(res, res, 1, Vulcant::VulcantImageFormat::R8G8B8A8_UNORM);
        auto               depthTarget  = device.createImage(res, res, 1, Vulcant::VulcantImageFormat::D32_SFLOAT);
        clearTestTargets(device, *colorTarget, *normalTarget, *depthTarget);

        renderer.render(*colorTarget, *normalTarget, *depthTarget, makeTestSceneData(glm::vec3(0.0f, 0.0f, 3.0f), res), sdf.getAABB(), glm::dmat4(1.0), glm::vec3(0.8f));
        std::vector<uint8_t> pixels    = colorTarget->readPixelsRgba8();
        size_t               centerIdx = (static_cast<size_t>(res / 2u) * res + (res / 2u)) * 4u;
        CHECK(pixels[centerIdx + 3u] == 255u);
        CHECK(pixels[centerIdx + 0u] > 0u);
        CHECK(pixels[3u] == 0u);
    }

    TEST_CASE("SdfRaycastRenderer/UpscaleCompositeFromLowResTarget")
    {
        Vulcant::VulcantV::VulcantVDevice device({}, false);
        SdfRaycastRenderer                renderer(device);
        CADacomb::Sdf                     sdf;
        std::string                       error;
        REQUIRE(renderer.setSdf(sdf, error));

        constexpr uint32_t lowRes     = 16u;
        constexpr uint32_t mainRes    = 32u;
        auto               lowColor   = device.createImage(lowRes, lowRes, 1, Vulcant::VulcantImageFormat::R32G32B32A32_SFLOAT);
        auto               lowNormal  = device.createImage(lowRes, lowRes, 1, Vulcant::VulcantImageFormat::R32G32B32A32_SFLOAT);
        auto               lowDepth   = device.createImage(lowRes, lowRes, 1, Vulcant::VulcantImageFormat::D32_SFLOAT);
        auto               mainColor  = device.createImage(mainRes, mainRes, 1, Vulcant::VulcantImageFormat::R8G8B8A8_UNORM);
        auto               mainNormal = device.createImage(mainRes, mainRes, 1, Vulcant::VulcantImageFormat::R8G8B8A8_UNORM);
        auto               mainDepth  = device.createImage(mainRes, mainRes, 1, Vulcant::VulcantImageFormat::D32_SFLOAT);
        lowColor->setUsage(Vulcant::VulcantImageUsage::SampleOnly);
        lowNormal->setUsage(Vulcant::VulcantImageUsage::SampleOnly);

        clearTestTargets(device, *lowColor, *lowNormal, *lowDepth);
        clearTestTargets(device, *mainColor, *mainNormal, *mainDepth);
        renderer.render(*lowColor, *lowNormal, *lowDepth, makeTestSceneData(glm::vec3(0.0f, 0.0f, 3.0f), lowRes), sdf.getAABB(), glm::dmat4(1.0), glm::vec3(0.8f));

        auto compVert = device.createSlangShader("struct VI { float3 p : POSITION; }; struct VO { float4 pos : SV_Position; float2 uv : TEXCOORD0; }; [shader(\"vertex\")] VO main(VI i) { VO o; o.pos "
                                                 "= float4(i.p.xy, 0.0, 1.0); o.uv = i.p.xy * 0.5 + 0.5; return o; }");
        auto compFrag = device.createSlangShader("[[vk::binding(0,0)]] Sampler2D lc; [[vk::binding(1,0)]] Sampler2D ln; struct FI { float4 pos : SV_Position; float2 uv : TEXCOORD0; }; struct FO { "
                                                 "float4 c : SV_Target0; float4 n : SV_Target1; float d : SV_Depth; }; [shader(\"fragment\")] FO main(FI i) { float4 c = lc.SampleLevel(i.uv, 0.0); "
                                                 "float4 n = ln.SampleLevel(i.uv, 0.0); if (c.a < 0.5) { discard; } FO o; o.c = float4(c.rgb, 1.0); o.n = float4(n.rgb, 1.0); o.d = n.a; return o; }");
        Vulcant::VulcantRasterizationConfig compCfg;
        compCfg.setCullMode(Vulcant::VulcantCullMode::None);
        compCfg.setClear(false);
        auto compPipe = device.createVulcanGraphicPipeline({ compFrag.get(), compVert.get() }, { mainColor.get(), mainNormal.get() }, mainDepth.get(), nullptr, compCfg);
        auto compSet  = device.createSet(
          {
            { lowColor->asResource(), lowNormal->asResource() }
        },
          *compFrag);

        const std::array<glm::vec3, 3> tri = { glm::vec3(-1.0f, -1.0f, 0.0f), glm::vec3(3.0f, -1.0f, 0.0f), glm::vec3(-1.0f, 3.0f, 0.0f) };
        auto                           vb  = device.createVertexBuffer(tri.size(), sizeof(glm::vec3), false);
        vb->uploadToGPU(tri.data(), tri.size(), 0);
        auto     ib      = device.createIndirectBuffer(1, sizeof(uint32_t) * 4);
        uint32_t draw[4] = { 3u, 1u, 0u, 0u };
        ib->uploadToGPU(draw, 1);

        auto cmd = device.createGraphicCommand();
        cmd->startRecord();
        cmd->beginRendering(*compPipe);
        cmd->setViewportAndScissor(glm::uvec2(mainRes, mainRes));
        cmd->drawIndirect(*ib, compSet.get(), vb.get());
        cmd->endRendering();
        cmd->endRecord();
        cmd->runAsync();
        cmd->wait();

        std::vector<uint8_t> pixels    = mainColor->readPixelsRgba8();
        size_t               centerIdx = (static_cast<size_t>(mainRes / 2u) * mainRes + (mainRes / 2u)) * 4u;
        CHECK(pixels[centerIdx + 3u] == 255u);
        CHECK(pixels[centerIdx + 0u] > 0u);
        CHECK(pixels[3u] == 0u);
    }
}
#endif
