#pragma once

#include "CADacomb/Geometry/CAD/Interface/Kernel/Tessellator.h"

namespace CADacomb::CAD
{
    // SMLib-backed tessellator converting B-Rep shapes to triangle meshes.
    class TessellatorSm final : public Tessellator
    {
      public:
        TessellatorSm();
        virtual ~TessellatorSm();

        std::unique_ptr<Triangulation> tessellate(const Shape& shape, const TessellationOptions& options) const override;
        std::unique_ptr<Triangulation> tessellateWithFaceIndices(const Shape& shape, const TessellationOptions& options, std::vector<size_t>& outTriangleFaceIndices) const override;
    };
}
