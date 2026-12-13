#include "CADacomb/Interpolation/ColorTable.h"

#include <algorithm>

namespace CADacomb::Interpolation
{
    ColorTable::ColorTable() {}

    ColorTable::ColorTable(const std::vector<Color>& colorsInput)
      : colors(colorsInput)
    {
    }

    ColorTable::~ColorTable() {}

    ColorTable ColorTable::fromGradient(const ColorGradient& gradient, size_t entryCount)
    {
        ColorTable table;
        if (entryCount == 0)
        {
            return table;
        }

        table.colors.reserve(entryCount);
        for (size_t i = 0; i < entryCount; i++)
        {
            double t = (entryCount > 1) ? (static_cast<double>(i) / static_cast<double>(entryCount - 1)) : 0.0;
            table.colors.push_back(gradient.evaluate(t));
        }
        return table;
    }

    const std::vector<Color>& ColorTable::getColors() const
    {
        return colors;
    }

    void ColorTable::setColors(const std::vector<Color>& newColors)
    {
        colors = newColors;
    }

    Color ColorTable::getColor(size_t index) const
    {
        return colors[index];
    }

    void ColorTable::setColor(size_t index, const Color& color)
    {
        if (index >= colors.size())
        {
            colors.resize(index + 1);
        }
        colors[index] = color;
    }

    size_t ColorTable::getSize() const
    {
        return colors.size();
    }

    bool ColorTable::isEmpty() const
    {
        return colors.empty();
    }

    void ColorTable::clear()
    {
        colors.clear();
    }

    nlohmann::json ColorTable::toJson() const
    {
        nlohmann::json colorsJson = nlohmann::json::array();
        for (const Color& color : colors)
        {
            colorsJson.push_back(color.toJson());
        }

        return {
            { "colors", colorsJson }
        };
    }

    ColorTable ColorTable::fromJson(const nlohmann::json& json)
    {
        ColorTable table;
        if (!json.contains("colors") || !json.at("colors").is_array())
        {
            return table;
        }

        const nlohmann::json& colorsJson = json.at("colors");
        table.colors.reserve(colorsJson.size());
        for (const nlohmann::json& entry : colorsJson)
        {
            table.colors.push_back(Color::fromJson(entry));
        }
        return table;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

namespace CADacomb::Interpolation
{
    TEST_CASE("ColorTable/JsonRoundTrip")
    {
        ColorTable original({ Color(0.0f, 0.0f, 0.0f, 0.0f), Color(1.0f, 0.25f, 0.5f, 1.0f), Color::fromHex("#33AAFF") });

        CHECK(original.getSize() == 3);
        CHECK_FALSE(original.isEmpty());

        nlohmann::json json     = original.toJson();
        ColorTable     restored = ColorTable::fromJson(json);

        REQUIRE(restored.getSize() == 3);
        CHECK(restored.getColor(1).r == Catch::Approx(1.0f));
        CHECK(restored.getColor(1).g == Catch::Approx(0.25f));
        CHECK(restored.getColor(2).b == Catch::Approx(original.getColor(2).b));
    }

    TEST_CASE("ColorTable/FromGradient")
    {
        ColorGradient gradient;
        gradient.setColorSpace(ColorInterpolation::LinearRGB);
        gradient.addStop(0.0, Color(0.0f, 0.0f, 0.0f, 1.0f));
        gradient.addStop(1.0, Color(1.0f, 1.0f, 1.0f, 1.0f));

        ColorTable table = ColorTable::fromGradient(gradient, 5);
        REQUIRE(table.getSize() == 5);
        CHECK(table.getColor(0).r == Catch::Approx(0.0f));
        CHECK(table.getColor(2).r == Catch::Approx(0.5f));
        CHECK(table.getColor(4).r == Catch::Approx(1.0f));
    }
}
#endif
