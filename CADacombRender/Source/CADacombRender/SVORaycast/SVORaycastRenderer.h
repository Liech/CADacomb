#pragma once

#include "CADacombRender/SVORaycast/SVORaycastParams.h"

#include <cstdint>
#include <glm/glm.hpp>
#include <memory>
#include <vector>

namespace CADacomb
{
    class AABB3;

    template<typename T>
    class SVO;

    namespace Interpolation
    {
        class ColorTable;
    }
}

namespace Vulcant::Toolkit
{
    struct SceneData;
}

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
    // Standalone GPU SVO raycast renderer using modular Slang shaders, coarse beam prepass, and proxy volume rasterization.
    class SVORaycastRenderer final
    {
      public:
        explicit SVORaycastRenderer(Vulcant::VulcantDevice& deviceInput);
        virtual ~SVORaycastRenderer();

        void uploadSVO(const CADacomb::SVO<bool>& svo);
        void uploadSVO(const CADacomb::SVO<uint8_t>& svo);
        void setColorTable(const CADacomb::Interpolation::ColorTable& colorTable);
        void clearColorTable();

        void render(Vulcant::VulcantImage&             colorTarget,
                    Vulcant::VulcantImage&             normalTarget,
                    Vulcant::VulcantImage&             depthTarget,
                    const Vulcant::Toolkit::SceneData& worldSceneData,
                    const CADacomb::AABB3&             volumeBounds,
                    const glm::dmat4&                  transformation,
                    const glm::vec3&                   baseColor,
                    float                              pixelLodScale = 1.0f,
                    uint32_t                           maxDepth      = 0);

        void renderSelectionMask(Vulcant::VulcantImage&             maskTarget,
                                 const Vulcant::Toolkit::SceneData& worldSceneData,
                                 const CADacomb::AABB3&             volumeBounds,
                                 const glm::dmat4&                  transformation,
                                 float                              pixelLodScale = 1.0f,
                                 uint32_t                           maxDepth      = 0);

        size_t   getUploadedNodeCount() const;
        uint32_t getUploadedDimension() const;

      private:
        template<typename T>
        void uploadSVOData(const CADacomb::SVO<T>& svo);
        void initializeResources();
        void ensurePipeline(Vulcant::VulcantImage& colorTarget, Vulcant::VulcantImage& normalTarget, Vulcant::VulcantImage& depthTarget);
        void invalidatePipeline();

        Vulcant::VulcantDevice&                          device;
        std::unique_ptr<Vulcant::VulcantShader>          vertShader;
        std::unique_ptr<Vulcant::VulcantShader>          fragShader;
        std::unique_ptr<Vulcant::VulcantShader>          beamShader;
        std::unique_ptr<Vulcant::VulcantGraphicPipeline> pipeline;
        std::unique_ptr<Vulcant::VulcantGraphicPipeline> maskPipeline;
        std::unique_ptr<Vulcant::VulcantSet>             descriptorSet;
        std::unique_ptr<Vulcant::VulcantSet>             beamDescriptorSet;
        std::unique_ptr<Vulcant::VulcantBuffer>          proxyVertexBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          indirectBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          sceneDataUbo;
        std::unique_ptr<Vulcant::VulcantBuffer>          raycastParamsUbo;
        std::unique_ptr<Vulcant::VulcantBuffer>          svoNodeBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          beamBuffer;
        std::unique_ptr<Vulcant::VulcantBuffer>          paletteBuffer;
        std::unique_ptr<Vulcant::VulcantComputeCommand>  beamCmd;
        std::unique_ptr<Vulcant::VulcantGraphicCommand>  drawCmd;
        SVORaycastParams                                 raycastParams;
        const Vulcant::VulcantImage*                     lastColorTarget = nullptr;
        const Vulcant::VulcantImage*                     lastMaskTarget  = nullptr;
        glm::ivec2                                       lastResolution{ 0, 0 };
        glm::ivec2                                       lastMaskResolution{ 0, 0 };
        uint32_t                                         beamWidth         = 0;
        uint32_t                                         beamHeight        = 0;
        uint32_t                                         beamTileSize      = 8;
        size_t                                           uploadedNodeCount = 0;
        uint32_t                                         uploadedDimension = 0;
        uint32_t                                         paletteSize       = 0;
    };
}
