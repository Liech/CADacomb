#include "CADacomb/Interpolation/ColorGradient.h"

#include "CADacomb/Interpolation/CurveInterpolator.h"

#include <algorithm>
#include <stdexcept>

namespace CADacomb::Interpolation
{
    ColorGradient::ColorGradient()
      : channels(4)
      , interpolation(InterpolationCurve::Linear)
      , colorSpace(ColorInterpolation::Oklab)
    {
    }

    ColorGradient::~ColorGradient() {}

    void ColorGradient::addStop(double position, const Color& color)
    {
        auto insertAt = std::upper_bound(stops.begin(), stops.end(), position, [](double p, const GradientStop<Color>& stop) { return p < stop.getPosition(); });
        stops.insert(insertAt, GradientStop<Color>(position, color));
        rebuildChannels();
    }

    void ColorGradient::removeStop(size_t index)
    {
        stops.erase(stops.begin() + index);
        rebuildChannels();
    }

    const std::vector<GradientStop<Color>>& ColorGradient::getStops() const
    {
        return stops;
    }

    InterpolationCurve ColorGradient::getInterpolation() const
    {
        return interpolation;
    }

    void ColorGradient::setInterpolation(InterpolationCurve newInterpolation)
    {
        interpolation = newInterpolation;
    }

    ColorInterpolation ColorGradient::getColorSpace() const
    {
        return colorSpace;
    }

    void ColorGradient::setColorSpace(ColorInterpolation newColorSpace)
    {
        colorSpace = newColorSpace;
        rebuildChannels();
    }

    Color ColorGradient::evaluate(double t) const
    {
        if (stops.empty())
        {
            return Color();
        }

        glm::dvec4 result;
        for (int i = 0; i < 4; i++)
        {
            result[i] = CurveInterpolator::evaluate(positions, channels[i], t, interpolation);
        }
        return Color::fromSpace(result, colorSpace);
    }

    nlohmann::json ColorGradient::toJson() const
    {
        nlohmann::json json;
        json["Version"]       = 1;
        json["Interpolation"] = static_cast<int>(interpolation);
        json["ColorSpace"]    = static_cast<int>(colorSpace);
        json["Stops"]         = nlohmann::json::array();
        for (const GradientStop<Color>& stop : stops)
        {
            json["Stops"].push_back({
              { "Position",       stop.getPosition() },
              {    "Color", stop.getValue().toJson() }
            });
        }
        return json;
    }

    ColorGradient ColorGradient::fromJson(const nlohmann::json& json)
    {
        if (json.at("Version").get<int>() != 1)
        {
            throw std::runtime_error("Unsupported ColorGradient version");
        }

        ColorGradient gradient;
        gradient.setInterpolation(static_cast<InterpolationCurve>(json.at("Interpolation").get<int>()));
        gradient.setColorSpace(static_cast<ColorInterpolation>(json.at("ColorSpace").get<int>()));
        for (const nlohmann::json& stop : json.at("Stops"))
        {
            gradient.addStop(stop.at("Position").get<double>(), Color::fromJson(stop.at("Color")));
        }
        return gradient;
    }

    void ColorGradient::rebuildChannels()
    {
        positions.clear();
        std::vector<glm::dvec4> spaceValues;
        for (const GradientStop<Color>& stop : stops)
        {
            positions.push_back(stop.getPosition());
            spaceValues.push_back(stop.getValue().toSpace(colorSpace));
        }

        if (!spaceValues.empty())
        {
            Color::resolveHues(spaceValues, colorSpace);
        }

        for (int i = 0; i < 4; i++)
        {
            channels[i].clear();
            for (const glm::dvec4& value : spaceValues)
            {
                channels[i].push_back(value[i]);
            }
        }
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("InterpolationColorGradient/EmptyReturnsBlack")
{
    CADacomb::Interpolation::ColorGradient gradient;
    CADacomb::Interpolation::Color         color = gradient.evaluate(0.5);

    CHECK(color.r == Catch::Approx(0.0f));
    CHECK(color.a == Catch::Approx(1.0f));
}

TEST_CASE("InterpolationColorGradient/LinearRGBMidpointAndClamp")
{
    CADacomb::Interpolation::ColorGradient gradient;
    gradient.setColorSpace(CADacomb::Interpolation::ColorInterpolation::LinearRGB);
    gradient.addStop(1.0, CADacomb::Interpolation::Color(1, 1, 1, 1));
    gradient.addStop(0.0, CADacomb::Interpolation::Color(0, 0, 0, 0));

    CHECK(gradient.evaluate(0.5).r == Catch::Approx(0.5f));
    CHECK(gradient.evaluate(0.5).a == Catch::Approx(0.5f));
    CHECK(gradient.evaluate(-1.0).r == Catch::Approx(0.0f));
    CHECK(gradient.evaluate(2.0).r == Catch::Approx(1.0f));
}

TEST_CASE("InterpolationColorGradient/HueUnwrapAcrossMultipleStops")
{
    CADacomb::Interpolation::ColorGradient gradient;
    gradient.setColorSpace(CADacomb::Interpolation::ColorInterpolation::HSV);
    gradient.addStop(0.0, CADacomb::Interpolation::Color::fromSRGB(1.0f, 0.0f, 0.1f));
    gradient.addStop(1.0, CADacomb::Interpolation::Color::fromSRGB(1.0f, 0.5f, 0.0f));

    CADacomb::Interpolation::Color color = gradient.evaluate(0.5);
    CHECK(color.toSRGB().r > 0.9f);
    CHECK(color.toSRGB().b < 0.2f);
}

TEST_CASE("InterpolationColorGradient/StopsMatchAtPositions")
{
    CADacomb::Interpolation::ColorGradient gradient;
    gradient.addStop(0.0, CADacomb::Interpolation::Color(1, 0, 0, 1));
    gradient.addStop(0.5, CADacomb::Interpolation::Color(0, 1, 0, 1));
    gradient.addStop(1.0, CADacomb::Interpolation::Color(0, 0, 1, 1));

    CADacomb::Interpolation::Color color = gradient.evaluate(0.5);
    CHECK(color.g == Catch::Approx(1.0f).margin(1e-3));
    CHECK(color.r == Catch::Approx(0.0f).margin(1e-3));
}

TEST_CASE("InterpolationColorGradient/JsonRoundTrip")
{
    CADacomb::Interpolation::ColorGradient gradient;
    gradient.setColorSpace(CADacomb::Interpolation::ColorInterpolation::Oklch);
    gradient.setInterpolation(CADacomb::Interpolation::InterpolationCurve::MonotoneCubic);
    gradient.addStop(0.0, CADacomb::Interpolation::Color(1, 0, 0, 1));
    gradient.addStop(1.0, CADacomb::Interpolation::Color(0, 0, 1, 1));

    CADacomb::Interpolation::ColorGradient loaded = CADacomb::Interpolation::ColorGradient::fromJson(gradient.toJson());
    CHECK(loaded.getColorSpace() == CADacomb::Interpolation::ColorInterpolation::Oklch);
    CHECK(loaded.getInterpolation() == CADacomb::Interpolation::InterpolationCurve::MonotoneCubic);
    CHECK(loaded.evaluate(0.5).g == Catch::Approx(gradient.evaluate(0.5).g));
}
#endif