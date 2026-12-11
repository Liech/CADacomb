#include "CADacomb/Interpolation/Gradient.h"

#include "CADacomb/Interpolation/CurveInterpolator.h"

#include <algorithm>
#include <stdexcept>

namespace CADacomb::Interpolation
{
    Gradient::Gradient()
      : interpolation(InterpolationCurve::Linear)
    {
    }

    Gradient::~Gradient() {}

    void Gradient::addStop(double position, double value)
    {
        auto insertAt = std::upper_bound(stops.begin(), stops.end(), position, [](double p, const GradientStop<double>& stop) { return p < stop.getPosition(); });
        stops.insert(insertAt, GradientStop<double>(position, value));
        rebuildChannels();
    }

    void Gradient::removeStop(size_t index)
    {
        stops.erase(stops.begin() + index);
        rebuildChannels();
    }

    const std::vector<GradientStop<double>>& Gradient::getStops() const
    {
        return stops;
    }

    InterpolationCurve Gradient::getInterpolation() const
    {
        return interpolation;
    }

    void Gradient::setInterpolation(InterpolationCurve newInterpolation)
    {
        interpolation = newInterpolation;
    }

    double Gradient::evaluate(double t) const
    {
        if (stops.empty())
        {
            return 0.0;
        }
        return CurveInterpolator::evaluate(positions, values, t, interpolation);
    }

    nlohmann::json Gradient::toJson() const
    {
        nlohmann::json json;
        json["Version"]       = 1;
        json["Interpolation"] = static_cast<int>(interpolation);
        json["Stops"]         = nlohmann::json::array();
        for (const GradientStop<double>& stop : stops)
        {
            json["Stops"].push_back({
              { "Position", stop.getPosition() },
              {    "Value",    stop.getValue() }
            });
        }
        return json;
    }

    Gradient Gradient::fromJson(const nlohmann::json& json)
    {
        if (json.at("Version").get<int>() != 1)
        {
            throw std::runtime_error("Unsupported Gradient version");
        }

        Gradient gradient;
        gradient.setInterpolation(static_cast<InterpolationCurve>(json.at("Interpolation").get<int>()));
        for (const nlohmann::json& stop : json.at("Stops"))
        {
            gradient.addStop(stop.at("Position").get<double>(), stop.at("Value").get<double>());
        }
        return gradient;
    }

    void Gradient::rebuildChannels()
    {
        positions.clear();
        values.clear();
        for (const GradientStop<double>& stop : stops)
        {
            positions.push_back(stop.getPosition());
            values.push_back(stop.getValue());
        }
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("InterpolationGradient/EmptyAndSingleStop")
{
    CADacomb::Interpolation::Gradient gradient;
    CHECK(gradient.evaluate(0.5) == Catch::Approx(0.0));

    gradient.addStop(0.3, 7.0);
    CHECK(gradient.evaluate(0.0) == Catch::Approx(7.0));
    CHECK(gradient.evaluate(1.0) == Catch::Approx(7.0));
}

TEST_CASE("InterpolationGradient/StopsStaySortedAndInterpolate")
{
    CADacomb::Interpolation::Gradient gradient;
    gradient.addStop(1.0, 10.0);
    gradient.addStop(0.0, 0.0);
    gradient.addStop(0.5, 1.0);

    CHECK(gradient.getStops()[0].getPosition() == Catch::Approx(0.0));
    CHECK(gradient.getStops()[1].getPosition() == Catch::Approx(0.5));
    CHECK(gradient.evaluate(0.25) == Catch::Approx(0.5));
    CHECK(gradient.evaluate(0.75) == Catch::Approx(5.5));
    CHECK(gradient.evaluate(-1.0) == Catch::Approx(0.0));
    CHECK(gradient.evaluate(2.0) == Catch::Approx(10.0));
}

TEST_CASE("InterpolationGradient/RemoveStopAndStepInterpolation")
{
    CADacomb::Interpolation::Gradient gradient;
    gradient.setInterpolation(CADacomb::Interpolation::InterpolationCurve::Step);
    gradient.addStop(0.0, 1.0);
    gradient.addStop(0.5, 2.0);
    gradient.addStop(1.0, 3.0);
    CHECK(gradient.evaluate(0.7) == Catch::Approx(2.0));

    gradient.removeStop(1);
    CHECK(gradient.evaluate(0.7) == Catch::Approx(1.0));
}

TEST_CASE("InterpolationGradient/JsonRoundTrip")
{
    CADacomb::Interpolation::Gradient gradient;
    gradient.setInterpolation(CADacomb::Interpolation::InterpolationCurve::Smoothstep);
    gradient.addStop(0.0, 1.0);
    gradient.addStop(1.0, 5.0);

    CADacomb::Interpolation::Gradient loaded = CADacomb::Interpolation::Gradient::fromJson(gradient.toJson());
    CHECK(loaded.getInterpolation() == CADacomb::Interpolation::InterpolationCurve::Smoothstep);
    CHECK(loaded.getStops().size() == 2);
    CHECK(loaded.evaluate(0.5) == Catch::Approx(gradient.evaluate(0.5)));
}
#endif