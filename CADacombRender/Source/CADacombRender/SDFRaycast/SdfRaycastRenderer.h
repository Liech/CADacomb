#pragma once

#include "CADacomb/Core/Util/AABB3.h"
#include "CADacomb/Geometry/SDF/Sdf.h"
#include "CADacombRender/SDFCompute/SdfSlangBuilder.h"
#include "CADacombRender/SDFRaycast/SdfRaycastParams.h"
#include "Vulcant/Toolkit/SceneData.h"

#include <glm/glm.hpp>
#include <memory>
#include <string>

namespace Vulcant
{
    class VulcantBuffer;
    class VulcantComputeCommand;
    class VulcantDevice;
    class VulcantGraphicCommand;
    class VulcantGraphicPipeline;
    class VulcantImage;
    class VulcantSet;
    class VulcantShader;
}

namespace CADacomb::Render
{
    // GPU sphere-tracing renderer for CADacomb::Sdf using runtime-compiled Slang shaders and buffer-driven curve grids.
    class SdfRaycastRenderer
    {
      public:
        explicit SdfRaycastRenderer(Vulcant::VulcantDevice& deviceInput);
        virtual ~SdfRaycastRenderer();

        bool setSdf(const CADacomb::Sdf& sdf, std::string& outError);
        void updateInputs(const CADacomb::Sdf& sdf);

        void render(Vulcant::VulcantImage&             colorTarget,
                    Vulcant::VulcantImage&             normalTarget,
                    Vulcant::VulcantImage&             depthTarget,
                    const Vulcant::Toolkit::SceneData& worldSceneData,
                    const CADacomb::AABB3&             volumeBounds,
                    const glm::dmat4&                  transformation,
                    const glm::vec3&                   baseColor,
                    uint32_t                           maxSteps        = 128u,
                    float                              hitEpsilon      = 0.0005f,
                    float                              stepScale       = 1.0f,
                    float                              normalEpsilon   = 0.001f,
                    float                              ambientStrength = 0.25f);

        bool   isReady() const;
        size_t getActiveGridIndexCount() const;

      private:
        void               initializeResources();
        void               ensurePipeline(Vulcant::VulcantImage& colorTarget, Vulcant::VulcantImage& normalTarget, Vulcant::VulcantImage& depthTarget);
        void               invalidatePipeline();
        void               uploadGpuInputs(const SdfGpuInputs& gpuInputs);
        void               pruneCurveGridsOnGpu(SdfGpuInputs& gpuInputs);
        static bool        hasAnyCurveData(const CADacomb::Sdf& sdf);
        static std::string buildVertexShaderSource();
        static std::string buildFragmentShaderSource(const CADacomb::Sdf& sdf);

        Vulcant::VulcantDevice&                          device;
        std::unique_ptr<Vulcant::VulcantShader>          vertShader;
        std::unique_ptr<Vulcant::VulcantShader>          fragShader;
        std::unique_ptr<Vulcant::VulcantShader>          pruneShader;
        std::unique_ptr<Vulcant::VulcantGraphicPipeline> pipeline;
        std::unique_ptr<Vulcant::VulcantSet>             descriptorSet;
        std::unique_ptr<Vulcant::VulcantBuffer>          proxyVertexBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          indirectBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          sceneDataUbo;
        std::unique_ptr<Vulcant::VulcantBuffer>          raycastParamsUbo;
        std::unique_ptr<Vulcant::VulcantBuffer>          numbersBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          gradientHeadersBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          gradientStopsBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          childTransformsBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          curveHeadersBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          curveSegmentsBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          gridHeadersBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          gridCellsBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          gridIndicesBuffer;
        std::unique_ptr<Vulcant::VulcantGraphicCommand>  drawCmd;
        std::unique_ptr<Vulcant::VulcantComputeCommand>  pruneCmd;
        SdfRaycastParams                                 raycastParams;
        const Vulcant::VulcantImage*                     lastColorTarget = nullptr;
        glm::ivec2                                       lastResolution{ 0, 0 };
        size_t                                           numbersCapacity     = 0;
        size_t                                           gradientHeaderCap   = 0;
        size_t                                           gradientStopCap     = 0;
        size_t                                           childTransformCap   = 0;
        size_t                                           curveHeaderCap      = 0;
        size_t                                           curveSegmentCap     = 0;
        size_t                                           gridHeaderCap       = 0;
        size_t                                           gridCellCap         = 0;
        size_t                                           gridIndexCap        = 0;
        size_t                                           activeGridIndexCount = 0;
        bool                                             lastFlipWinding     = false;
        std::string                                      lastFragmentShaderSource;
    };
}
