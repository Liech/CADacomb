#pragma once

#include "CADacomb/Geometry/SDF/SdfCurveData.h"
#include "CADacombRender/SDFCompute/SdfGpuChildData.h"
#include "CADacombRender/SDFCompute/SdfGpuCurveHeader.h"
#include "CADacombRender/SDFCompute/SdfGpuCurveSegment.h"
#include "CADacombRender/SDFCompute/SdfGpuGridCell.h"
#include "CADacombRender/SDFCompute/SdfGpuGridHeader.h"
#include "CADacombRender/SDFCompute/SdfGpuInputs.h"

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
    // Emits Slang SDF evaluation code and collects GPU input buffers for a CADacomb::Sdf tree.
    class SdfSlangBuilder final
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
