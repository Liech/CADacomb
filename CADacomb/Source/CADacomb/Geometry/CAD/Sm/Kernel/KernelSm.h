#pragma once

#include "CADacomb/Geometry/CAD/Interface/Kernel/Kernel.h"
#include "CurveBuilderSm.h"
#include "ShapeBuilderSm.h"
#include "ShapeOperationsSm.h"
#include "StepIOSm.h"
#include "TessellatorSm.h"

namespace CADacomb::CAD
{
    // SMLib-backed CAD kernel facade owning all SMLib subsystem implementations.
    class KernelSm final : public Kernel
    {
      public:
        KernelSm();
        virtual ~KernelSm();

        const CurveBuilder&    getCurveBuilder() const override;
        const ShapeBuilder&    getShapeBuilder() const override;
        const ShapeOperations& getOperations() const override;
        const Tessellator&     getTessellator() const override;
        const StepIO&          getStepIO() const override;

      private:
        CurveBuilderSm    curveBuilder;
        ShapeBuilderSm    shapeBuilder;
        ShapeOperationsSm operations;
        TessellatorSm     tessellator;
        StepIOSm          stepIO;
    };
}
