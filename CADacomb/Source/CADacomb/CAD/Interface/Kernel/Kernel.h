#pragma once

#include "CurveBuilder.h"
#include "ShapeBuilder.h"
#include "ShapeOperations.h"
#include "StepIO.h"
#include "Tessellator.h"

namespace CADacomb::CAD
{
    // Facade providing access to CAD kernel subsystems for building, operating on, tessellating, and serializing B-Rep shapes.
    class Kernel
    {
      public:
        Kernel();
        virtual ~Kernel();

        virtual const CurveBuilder&    getCurveBuilder() const = 0;
        virtual const ShapeBuilder&    getShapeBuilder() const = 0;
        virtual const ShapeOperations& getOperations() const   = 0;
        virtual const Tessellator&     getTessellator() const  = 0;
        virtual const StepIO&          getStepIO() const       = 0;
    };
}
