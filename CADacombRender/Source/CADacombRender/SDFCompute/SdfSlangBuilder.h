#pragma once

#include "CADacomb/Geometry/SDF/Sdf.h"

#include <cstddef>
#include <cstdint>
#include <glm/glm.hpp>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace CADacomb::Render
{
    // Emits Slang SDF evaluation code and collects GPU input buffers for a CADacomb::Sdf tree.
    class SdfSlangBuilder
    {
      public:
        SdfSlangBuilder();
        virtual ~SdfSlangBuilder();

        static std::string emitSlangSdfModule(const CADacomb::Sdf& sdf, uint32_t bindingStart);
        static void        collectInputs(const CADacomb::Sdf&     sdf,
                                         std::vector<float>&      outNumbers,
                                         std::vector<glm::uvec4>& outGradientHeaders,
                                         std::vector<glm::vec4>&  outGradientStops,
                                         std::vector<glm::mat4>&  outChildTransforms);
        static std::mutex& getComputeMutex();

      private:
        static void emitSlangChildNode(std::ostringstream&  out,
                                       const CADacomb::Sdf& childSdf,
                                       size_t&              numberOffset,
                                       size_t&              gradientOffset,
                                       size_t&              transformOffset,
                                       size_t&              nodeCounter,
                                       size_t&              outEvalId);
        static void collectInputsPostOrder(const CADacomb::Sdf&     sdf,
                                           std::vector<float>&      outNumbers,
                                           std::vector<glm::uvec4>& outGradientHeaders,
                                           std::vector<glm::vec4>&  outGradientStops,
                                           std::vector<glm::mat4>&  outChildTransforms);

        static std::mutex computeMutex;
    };
}
