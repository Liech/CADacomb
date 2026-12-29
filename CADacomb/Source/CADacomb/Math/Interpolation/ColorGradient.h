#pragma once

#include "CADacomb/Math/Interpolation/Color.h"
#include "CADacomb/Math/Interpolation/ColorInterpolation.h"
#include "CADacomb/Math/Interpolation/GradientStop.h"
#include "CADacomb/Math/Interpolation/InterpolationCurve.h"

#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb::Interpolation
{
    // Maps a position (usually 0-1) to a Color. The curve shapes the transition between stops, the color space decides how the colors are blended.
    class ColorGradient final
    {
      public:
        ColorGradient();
        virtual ~ColorGradient();

        void addStop(double position, const Color& color);
        void removeStop(size_t index);

        const std::vector<GradientStop<Color>>& getStops() const;

        InterpolationCurve getInterpolation() const;
        void               setInterpolation(InterpolationCurve interpolation);

        ColorInterpolation getColorSpace() const;
        void               setColorSpace(ColorInterpolation colorSpace);

        Color evaluate(double t) const;

        nlohmann::json       toJson() const;
        static ColorGradient fromJson(const nlohmann::json& json);

      private:
        void rebuildChannels();

        std::vector<GradientStop<Color>> stops;
        std::vector<double>              positions;
        std::vector<std::vector<double>> channels;
        InterpolationCurve               interpolation;
        ColorInterpolation               colorSpace;
    };
}