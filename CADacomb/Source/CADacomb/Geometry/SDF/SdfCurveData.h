#pragma once

#include "CADacomb/Math/Formula/Formula.h"

#include <cstdint>
#include <glm/glm.hpp>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace CADacomb
{
    // Sampled point and rotation-minimizing frame along a curve for SDF evaluation.
    struct SdfCurveFrame
    {
        glm::dvec3 point     = glm::dvec3(0.0);
        glm::dvec3 right     = glm::dvec3(1.0, 0.0, 0.0);
        glm::dvec3 up        = glm::dvec3(0.0, 1.0, 0.0);
        double     arcLength = 0.0;
    };

    // Single sampled curve polyline with arc-length metadata.
    struct SdfCurveEntry
    {
        std::vector<SdfCurveFrame> frames;
        double                     length      = 0.0;
        double                     globalStart = 0.0;
    };

    // Single cell in a 3D spatial culling grid over a curve set.
    struct SdfCurveGridCell
    {
        uint32_t listOffset = 0u;
        uint32_t curveCount = 0u;
        float    emptyDist  = 0.0f;
        uint32_t pad        = 0u;
    };

    // 3D uniform spatial culling grid with distance-sorted curve lists and empty-space distances.
    struct SdfCurveGrid
    {
        glm::vec3                     gridMin     = glm::vec3(0.0f);
        glm::vec3                     cellSize    = glm::vec3(1.0f);
        glm::vec3                     invCellSize = glm::vec3(1.0f);
        glm::uvec3                    dim         = glm::uvec3(1u, 1u, 1u);
        std::vector<SdfCurveGridCell> cells;
        std::vector<uint32_t>         curveIndices;
    };

    // Structured curve set + user formula backing a CurveSdf node for buffer-driven GPU evaluation and CPU fallback.
    class SdfCurveData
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
