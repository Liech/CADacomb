#pragma once

#include "CADacomb/Geometry/CAD/Interface/Topology/Shape.h"
#include "CADacomb/Geometry/Triangle/Triangulation.h"
#include "TessellationOptions.h"
#include <memory>
#include <vector>

namespace CADacomb::CAD
{
    // Tessellates B-Rep shapes into triangle meshes with optional per-triangle B-Rep face mapping.
    class Tessellator
    {
      public:
        Tessellator();
        virtual ~Tessellator();

        virtual std::unique_ptr<Triangulation> tessellate(const Shape& shape, const TessellationOptions& options) const                                                             = 0;
        virtual std::unique_ptr<Triangulation> tessellateWithFaceIndices(const Shape& shape, const TessellationOptions& options, std::vector<size_t>& outTriangleFaceIndices) const = 0;
    };
}
