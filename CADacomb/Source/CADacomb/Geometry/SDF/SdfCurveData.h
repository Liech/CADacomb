#pragma once

#include "CADacomb/Geometry/SDF/SdfCurveEntry.h"
#include "CADacomb/Geometry/SDF/SdfCurveFrame.h"
#include "CADacomb/Geometry/SDF/SdfCurveGrid.h"
#include "CADacomb/Geometry/SDF/SdfCurveGridCell.h"

#include <cstdint>
#include <glm/glm.hpp>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace CADacomb
{
    class Formula;
}

namespace CADacomb
{
    // Structured curve set + user formula backing a CurveSdf node for buffer-driven GPU evaluation and CPU fallback.
    class SdfCurveData final
    {
      public:
        SdfCurveData();
        virtual ~SdfCurveData();

        bool isEmpty() const;

        const std::vector<SdfCurveEntry>& getCurves() const;
        void                              setCurves(const std::vector<SdfCurveEntry>& newCurves);

        double getTotalLength() const;
        void   setTotalLength(double newTotalLength);

        double getPadding() const;
        void   setPadding(double newPadding);

        double getSmoothBlend() const;
        void   setSmoothBlend(double newSmoothBlend);

        const std::string& getUserHelper() const;
        void               setUserHelper(const std::string& newUserHelper);

        const std::string& getUserExpression() const;
        void               setUserExpression(const std::string& newUserExpression);

        SdfCurveGrid buildCullingGrid(uint32_t maxDim = 24u) const;
        static void  recomputeEmptyDistances(SdfCurveGrid& grid);

        Formula emitStandaloneFormula(const std::string& formulaName, const std::string& suffix) const;

        nlohmann::json      toJson() const;
        static SdfCurveData fromJson(const nlohmann::json& json);

      private:
        std::vector<SdfCurveEntry> curves;
        double                     totalLength = 0.0;
        double                     padding     = 0.5;
        double                     smoothBlend = 0.0;
        std::string                userHelper;
        std::string                userExpression;
    };
}
