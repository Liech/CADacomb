#pragma once

#include "CADacomb/Geometry/SDF/SdfCurveData.h"

#include <cstddef>
#include <cstdint>
#include <glm/glm.hpp>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace CADacomb
{
    class Sdf;
}

namespace CADacomb::Render
{
    // GPU-packed per-curve header matching SdfGpuCurveHeader in Slang.
    struct SdfGpuCurveHeader
    {
        glm::uvec4 meta    = glm::uvec4(0u);   // x=segOffset, y=segCount, z=curveIndex, w=curveCount
        glm::vec4  lengths = glm::vec4(0.0f);  // x=length, y=invLength, z=globalStart, w=invTotalLength
        glm::vec4  bounds  = glm::vec4(0.0f);  // x=padBound, y=smoothBlend, z=0, w=0
    };

    // GPU-packed per-segment polyline frame matching SdfGpuCurveSegment in Slang.
    struct SdfGpuCurveSegment
    {
        glm::vec4 pointA_invBaDot = glm::vec4(0.0f);
        glm::vec4 ba_arcStart     = glm::vec4(0.0f);
        glm::vec4 rightA_ds       = glm::vec4(0.0f);
        glm::vec4 dRight          = glm::vec4(0.0f);
        glm::vec4 upA             = glm::vec4(0.0f);
        glm::vec4 dUp             = glm::vec4(0.0f);
    };

    // GPU-packed 3D culling grid header matching SdfGpuGridHeader in Slang.
    struct SdfGpuGridHeader
    {
        glm::vec4  gridMin     = glm::vec4(0.0f); // xyz=gridMin, w=cellHalfDiag
        glm::vec4  invCellSize = glm::vec4(1.0f); // xyz=invCellSize, w=0
        glm::uvec4 gridDim     = glm::uvec4(0u);  // xyz=dim (x==0 => empty curve set), w=cellOffset
    };

    // GPU-packed 3D culling grid cell matching SdfGpuGridCell in Slang.
    struct SdfGpuGridCell
    {
        uint32_t listOffset = 0u;
        uint32_t curveCount = 0u;
        float    emptyDist  = 0.0f;
        uint32_t pad        = 0u;
    };

    // GPU-packed per-child transform and CSG parameters matching SdfGpuChildData in Slang.
    struct SdfGpuChildData
    {
        glm::mat4 invTransform = glm::mat4(1.0f);
        glm::vec4 params       = glm::vec4(1.0f, 0.0f, 0.0f, 0.0f); // x=enabled, y=smoothness, z=op (0=Add,1=Sub,2=Int), w=0
    };

    // Collected GPU input buffers for a CADacomb::Sdf tree (numbers, gradients, child transforms/CSG params, and curve grids).
    struct SdfGpuInputs
    {
        std::vector<float>                  numbers;
        std::vector<glm::uvec4>             gradientHeaders;
        std::vector<glm::vec4>              gradientStops;
        std::vector<SdfGpuChildData>        childTransforms;
        std::vector<SdfGpuCurveHeader>      curveHeaders;
        std::vector<SdfGpuCurveSegment>     curveSegments;
        std::vector<SdfGpuGridHeader>       gridHeaders;
        std::vector<SdfGpuGridCell>         gridCells;
        std::vector<uint32_t>               gridIndices;
        std::vector<CADacomb::SdfCurveGrid> cpuGrids;
        std::vector<uint32_t>               curveSetCurveOffsets;
    };

    // Emits Slang SDF evaluation code and collects GPU input buffers for a CADacomb::Sdf tree.
    class SdfSlangBuilder
    {
      public:
        static constexpr uint32_t kBindingCount = 9u;

        SdfSlangBuilder();
        virtual ~SdfSlangBuilder();

        static std::string emitSlangSdfModule(const CADacomb::Sdf& sdf, uint32_t bindingStart);
        static std::string emitSlangGridPruneShader(const CADacomb::Sdf& sdf);
        static void        collectInputs(const CADacomb::Sdf& sdf, SdfGpuInputs& outInputs, uint32_t gridMaxDim = 24u);
        static void        rebuildGridBuffersFromCpuGrids(SdfGpuInputs& inputs);
        static std::mutex& getComputeMutex();

      private:
        static void emitCurveNodeCode(std::ostringstream& out, const CADacomb::Sdf& nodeSdf, size_t curveSetIdx, const std::string& indent);
        static void emitSlangChildNode(std::ostringstream&  out,
                                       const CADacomb::Sdf& childSdf,
                                       size_t&              numberOffset,
                                       size_t&              gradientOffset,
                                       size_t&              transformOffset,
                                       size_t&              curveSetOffset,
                                       size_t&              nodeCounter,
                                       size_t&              outEvalId,
                                       size_t&              outTransformIdx,
                                       std::vector<size_t>& outCurveSetNodeIds);
        static void collectInputsPostOrder(const CADacomb::Sdf& sdf, SdfGpuInputs& outInputs, uint32_t gridMaxDim);

        static std::mutex computeMutex;
    };
}
