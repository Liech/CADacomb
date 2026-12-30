#include "CADacombRender/SVORaycast/SVORaycastRenderer.h"

#include "CADacomb/Core/Util/AABB3.h"
#include "CADacomb/Geometry/Volume/SVO/SVO.h"
#include "CADacomb/Math/Interpolation/ColorTable.h"
#include "CADacombRender/SVORaycast/GPUSVONode.h"
#include "SVORaycast/Raytracing/Beam/SVORaycast_Beam_comp.h"
#include "SVORaycast/Renderer/SVORaycast_Default_frag.h"
#include "SVORaycast/Renderer/SVORaycast_vert.h"
#include "Vulcant/Interface/Graphic/VulcantCullMode.h"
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
#include <vector>

namespace CADacomb::Render
{
    SVORaycastRenderer::SVORaycastRenderer(Vulcant::VulcantDevice& deviceInput)
      : device(deviceInput)
    {
        initializeResources();
    }

    SVORaycastRenderer::~SVORaycastRenderer()
    {
        if (beamCmd)
        {
            beamCmd->wait();
            beamCmd.reset();
        }
        if (drawCmd)
        {
            drawCmd->wait();
            drawCmd.reset();
        }
        beamDescriptorSet.reset();
        descriptorSet.reset();
        pipeline.reset();
        paletteBuffer.reset();
        beamBuffer.reset();
        svoNodeBuffer.reset();
        raycastParamsUbo.reset();
        sceneDataUbo.reset();
        indirectBuffer.reset();
        proxyVertexBuffer.reset();
        beamShader.reset();
        fragShader.reset();
        vertShader.reset();
    }

    void SVORaycastRenderer::initializeResources()
    {
        sceneDataUbo     = device.createUniform(1, sizeof(Vulcant::Toolkit::SceneData));
        raycastParamsUbo = device.createUniform(1, sizeof(SVORaycastParams));
        indirectBuffer   = device.createIndirectBuffer(1, sizeof(uint32_t) * 4);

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

        glm::vec4 defaultColor(1.0f);
        paletteBuffer = device.createBuffer(1, sizeof(glm::vec4), false);
        paletteBuffer->uploadToGPU(&defaultColor, 1, 0);
        paletteSize = 0u;

        auto vertSpirv = std::vector<uint32_t>(SVORaycast_vert_spirv, SVORaycast_vert_spirv + SVORaycast_vert_spirv_sizeInBytes / sizeof(uint32_t));
        auto fragSpirv = std::vector<uint32_t>(SVORaycast_Default_frag_spirv, SVORaycast_Default_frag_spirv + SVORaycast_Default_frag_spirv_sizeInBytes / sizeof(uint32_t));
        auto beamSpirv = std::vector<uint32_t>(SVORaycast_Beam_comp_spirv, SVORaycast_Beam_comp_spirv + SVORaycast_Beam_comp_spirv_sizeInBytes / sizeof(uint32_t));
        vertShader     = device.createShader(vertSpirv);
        fragShader     = device.createShader(fragSpirv);
        beamShader     = device.createShader(beamSpirv);
        beamCmd        = device.createComputeCommand();
        drawCmd        = device.createGraphicCommand();
    }

    template<typename T>
    void SVORaycastRenderer::uploadSVOData(const CADacomb::SVO<T>& svo)
    {
        const auto& rawNodes  = svo.getRaw();
        size_t      nodeCount = rawNodes.size();
        uploadedNodeCount     = nodeCount;
        uploadedDimension     = svo.getDimension();

        if (nodeCount == 0)
        {
            svoNodeBuffer.reset();
            beamDescriptorSet.reset();
            descriptorSet.reset();
            return;
        }

        beamCmd->wait();
        drawCmd->wait();
        svoNodeBuffer = device.createBuffer(nodeCount, sizeof(GPUSVONode), false);

        constexpr size_t        uploadBatchSize = 65536;
        std::vector<GPUSVONode> stagingBatch;
        stagingBatch.reserve(std::min(nodeCount, uploadBatchSize));

        size_t offset = 0;
        while (offset < nodeCount)
        {
            size_t count = std::min(uploadBatchSize, nodeCount - offset);
            stagingBatch.resize(count);
            for (size_t i = 0; i < count; i++)
            {
                const auto& src        = rawNodes[offset + i];
                uint32_t    materialId = static_cast<uint32_t>(src.value);
                uint32_t    childPtr   = src.childPointer;
                uint32_t    validMask  = 0u;

                if (childPtr != 0xFFFFFFFFu)
                {
                    for (uint32_t c = 0; c < 8u; c++)
                    {
                        const auto& child = rawNodes[static_cast<size_t>(childPtr) + c];
                        if (child.value != T{} || child.childPointer != 0xFFFFFFFFu)
                        {
                            validMask |= (1u << c);
                        }
                    }

                    if (validMask == 0u)
                    {
                        childPtr = 0xFFFFFFFFu;
                    }
                }

                stagingBatch[i] = GPUSVONode(childPtr, materialId, validMask);
            }
            svoNodeBuffer->uploadToGPU(stagingBatch.data(), count, offset);
            offset += count;
        }

        beamDescriptorSet.reset();
        descriptorSet.reset();
    }

    void SVORaycastRenderer::uploadSVO(const CADacomb::SVO<bool>& svo)
    {
        uploadSVOData(svo);
    }

    void SVORaycastRenderer::uploadSVO(const CADacomb::SVO<uint8_t>& svo)
    {
        uploadSVOData(svo);
    }

    void SVORaycastRenderer::setColorTable(const CADacomb::Interpolation::ColorTable& colorTable)
    {
        if (colorTable.isEmpty())
        {
            clearColorTable();
            return;
        }

        drawCmd->wait();
        const std::vector<CADacomb::Interpolation::Color>& colors = colorTable.getColors();
        std::vector<glm::vec4>                             gpuColors;
        gpuColors.reserve(colors.size());
        for (const CADacomb::Interpolation::Color& color : colors)
        {
            gpuColors.emplace_back(color.r, color.g, color.b, color.a);
        }

        paletteBuffer = device.createBuffer(gpuColors.size(), sizeof(glm::vec4), false);
        paletteBuffer->uploadToGPU(gpuColors.data(), gpuColors.size(), 0);
        paletteSize = static_cast<uint32_t>(gpuColors.size());
        descriptorSet.reset();
    }

    void SVORaycastRenderer::clearColorTable()
    {
        paletteSize = 0u;
    }

    void SVORaycastRenderer::invalidatePipeline()
    {
        beamDescriptorSet.reset();
        descriptorSet.reset();
        maskPipeline.reset();
        pipeline.reset();
        lastMaskTarget     = nullptr;
        lastMaskResolution = { 0, 0 };
    }

    void SVORaycastRenderer::ensurePipeline(Vulcant::VulcantImage& colorTarget, Vulcant::VulcantImage& normalTarget, Vulcant::VulcantImage& depthTarget)
    {
        if (!pipeline)
        {
            std::vector<Vulcant::VulcantShader*> shaders          = { fragShader.get(), vertShader.get() };
            std::vector<Vulcant::VulcantImage*>  colorAttachments = { &colorTarget, &normalTarget };

            Vulcant::VulcantRasterizationConfig rasterConfig;
            rasterConfig.setCullMode(Vulcant::VulcantCullMode::None);
            rasterConfig.setClear(false);

            pipeline = device.createVulcanGraphicPipeline(shaders, colorAttachments, &depthTarget, nullptr, rasterConfig);
        }

        if (!beamDescriptorSet)
        {
            std::vector<std::vector<std::shared_ptr<Vulcant::VulcantResource>>> sets;
            sets.push_back({ sceneDataUbo->asResource(), raycastParamsUbo->asResource(), svoNodeBuffer->asResource(), beamBuffer->asResource() });
            beamDescriptorSet = device.createSet(sets, *beamShader);
        }

        if (!descriptorSet)
        {
            std::vector<std::vector<std::shared_ptr<Vulcant::VulcantResource>>> sets;
            sets.push_back({ sceneDataUbo->asResource(), raycastParamsUbo->asResource(), svoNodeBuffer->asResource(), beamBuffer->asResource(), paletteBuffer->asResource() });
            descriptorSet = device.createSet(sets, *fragShader);
        }
    }

    void SVORaycastRenderer::render(Vulcant::VulcantImage&             colorTarget,
                                    Vulcant::VulcantImage&             normalTarget,
                                    Vulcant::VulcantImage&             depthTarget,
                                    const Vulcant::Toolkit::SceneData& worldSceneData,
                                    const CADacomb::AABB3&             volumeBounds,
                                    const glm::dmat4&                  transformation,
                                    const glm::vec3&                   baseColor,
                                    float                              pixelLodScale,
                                    uint32_t                           maxDepth)
    {
        if (!svoNodeBuffer)
        {
            return;
        }

        glm::ivec2 targetRes = colorTarget.getResolution();
        if (targetRes.x <= 0 || targetRes.y <= 0)
        {
            return;
        }

        if (targetRes != lastResolution || &colorTarget != lastColorTarget)
        {
            lastResolution  = targetRes;
            lastColorTarget = &colorTarget;
            beamWidth       = (static_cast<uint32_t>(targetRes.x) + beamTileSize - 1u) / beamTileSize + 1u;
            beamHeight      = (static_cast<uint32_t>(targetRes.y) + beamTileSize - 1u) / beamTileSize + 1u;
            invalidatePipeline();
            beamBuffer = device.createBuffer(static_cast<size_t>(beamWidth) * static_cast<size_t>(beamHeight), sizeof(float), true);
            beamCmd    = device.createComputeCommand();
            drawCmd    = device.createGraphicCommand();
        }

        ensurePipeline(colorTarget, normalTarget, depthTarget);

        sceneDataUbo->uploadToGPU(&worldSceneData, 1);

        raycastParams.setTransformation(transformation);
        raycastParams.aabbMin       = glm::vec4(glm::vec3(volumeBounds.getMin()), 0.0f);
        raycastParams.aabbSize      = glm::vec4(glm::vec3(volumeBounds.getSize()), 0.0f);
        raycastParams.baseColor     = glm::vec4(baseColor, 1.0f);
        raycastParams.svoDimension  = uploadedDimension;
        raycastParams.maxSteps      = 512u;
        raycastParams.maxDepth      = maxDepth;
        raycastParams.pixelLodScale = std::max(0.25f, pixelLodScale);
        raycastParams.beamWidth     = beamWidth;
        raycastParams.beamHeight    = beamHeight;
        raycastParams.beamTileSize  = beamTileSize;
        raycastParams.beamEnabled   = 1u;
        raycastParams.paletteSize   = paletteSize;
        raycastParams.maskMode      = 0;
        raycastParamsUbo->uploadToGPU(&raycastParams, 1);

        glm::ivec3 beamGroups(static_cast<int>((beamWidth + 7u) / 8u), static_cast<int>((beamHeight + 7u) / 8u), 1);
        beamCmd->wait();
        beamCmd->startRecord();
        beamCmd->add(beamGroups, *beamDescriptorSet, *beamShader);
        beamCmd->addBarrier(*beamBuffer);
        beamCmd->endRecord();
        beamCmd->runSync();

        drawCmd->wait();
        drawCmd->startRecord();
        drawCmd->beginRendering(*pipeline);
        drawCmd->setViewportAndScissor(glm::uvec2(targetRes.x, targetRes.y));
        drawCmd->drawIndirect(*indirectBuffer, descriptorSet.get(), proxyVertexBuffer.get());
        drawCmd->endRendering();
        drawCmd->endRecord();
        drawCmd->runAsync();
        drawCmd->wait();
    }

    void SVORaycastRenderer::renderSelectionMask(Vulcant::VulcantImage&             maskTarget,
                                                 const Vulcant::Toolkit::SceneData& worldSceneData,
                                                 const CADacomb::AABB3&             volumeBounds,
                                                 const glm::dmat4&                  transformation,
                                                 float                              pixelLodScale,
                                                 uint32_t                           maxDepth)
    {
        if (!svoNodeBuffer)
        {
            return;
        }

        glm::ivec2 targetRes = maskTarget.getResolution();
        if (targetRes.x <= 0 || targetRes.y <= 0)
        {
            return;
        }

        if (targetRes != lastMaskResolution || &maskTarget != lastMaskTarget)
        {
            lastMaskResolution = targetRes;
            lastMaskTarget     = &maskTarget;
            if (drawCmd)
            {
                drawCmd->wait();
            }
            maskPipeline.reset();
        }

        if (!maskPipeline)
        {
            std::vector<Vulcant::VulcantShader*> shaders          = { fragShader.get(), vertShader.get() };
            std::vector<Vulcant::VulcantImage*>  colorAttachments = { &maskTarget };

            Vulcant::VulcantRasterizationConfig rasterConfig;
            rasterConfig.setCullMode(Vulcant::VulcantCullMode::None);
            rasterConfig.setClear(false);

            maskPipeline = device.createVulcanGraphicPipeline(shaders, colorAttachments, nullptr, nullptr, rasterConfig);
        }

        if (!descriptorSet)
        {
            std::vector<std::vector<std::shared_ptr<Vulcant::VulcantResource>>> sets;
            sets.push_back({ sceneDataUbo->asResource(), raycastParamsUbo->asResource(), svoNodeBuffer->asResource(), beamBuffer->asResource(), paletteBuffer->asResource() });
            descriptorSet = device.createSet(sets, *fragShader);
        }

        sceneDataUbo->uploadToGPU(&worldSceneData, 1);

        raycastParams.setTransformation(transformation);
        raycastParams.aabbMin       = glm::vec4(glm::vec3(volumeBounds.getMin()), 0.0f);
        raycastParams.aabbSize      = glm::vec4(glm::vec3(volumeBounds.getSize()), 0.0f);
        raycastParams.baseColor     = glm::vec4(1.0f);
        raycastParams.svoDimension  = uploadedDimension;
        raycastParams.maxSteps      = 512u;
        raycastParams.maxDepth      = maxDepth;
        raycastParams.pixelLodScale = std::max(0.25f, pixelLodScale);
        raycastParams.beamWidth     = beamWidth;
        raycastParams.beamHeight    = beamHeight;
        raycastParams.beamTileSize  = beamTileSize;
        raycastParams.beamEnabled   = 0u;
        raycastParams.paletteSize   = paletteSize;
        raycastParams.maskMode      = 1;
        raycastParamsUbo->uploadToGPU(&raycastParams, 1);

        drawCmd->wait();
        drawCmd->startRecord();
        drawCmd->beginRendering(*maskPipeline);
        drawCmd->setViewportAndScissor(glm::uvec2(targetRes.x, targetRes.y));
        drawCmd->drawIndirect(*indirectBuffer, descriptorSet.get(), proxyVertexBuffer.get());
        drawCmd->endRendering();
        drawCmd->endRecord();
        drawCmd->runAsync();
        drawCmd->wait();
    }

    size_t SVORaycastRenderer::getUploadedNodeCount() const
    {
        return uploadedNodeCount;
    }

    uint32_t SVORaycastRenderer::getUploadedDimension() const
    {
        return uploadedDimension;
    }
}

#ifdef ISTESTPROJECT
#include "Vulcant/VulcantV/VulcantVDevice.h"
#include <catch2/catch_test_macros.hpp>

namespace CADacomb::Render
{
    TEST_CASE("SVORaycastRenderer/UploadSVO")
    {
        Vulcant::VulcantV::VulcantVDevice device({}, false);
        SVORaycastRenderer                renderer(device);

        CADacomb::SVO<bool> svo(16, false);
        svo.setVoxel({ 4, 4, 4 }, true);
        svo.setVoxel({ 12, 8, 2 }, true);

        renderer.uploadSVO(svo);

        CHECK(renderer.getUploadedDimension() == 16u);
        CHECK(renderer.getUploadedNodeCount() == svo.getRaw().size());
    }
}
#endif
