#pragma once

#include "CADacomb/Math/Interpolation/GradientStop.h"
#include "CADacomb/Math/Interpolation/InterpolationCurve.h"

#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb::Interpolation
{
    // Maps a position (usually 0-1) to a scalar by interpolating between stops. Stops are kept sorted; evaluation clamps outside the stop range.
    class Gradient final
    {
      public:
        Gradient();
        virtual ~Gradient();

        void addStop(double position, double value);
        void removeStop(size_t index);

        const std::vector<GradientStop<double>>& getStops() const;

        InterpolationCurve getInterpolation() const;
        void               setInterpolation(InterpolationCurve interpolation);

        double evaluate(double t) const;

        nlohmann::json  toJson() const;
        static Gradient fromJson(const nlohmann::json& json);

      private:
        void rebuildChannels();

        std::vector<GradientStop<double>> stops;
        std::vector<double>               positions;
        std::vector<double>               values;
        InterpolationCurve                interpolation;
    };
}