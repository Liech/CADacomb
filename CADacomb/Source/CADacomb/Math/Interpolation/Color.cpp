#include "CADacomb/Math/Interpolation/Color.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace CADacomb::Interpolation
{
    Color::Color()
      : r(0.0f)
      , g(0.0f)
      , b(0.0f)
      , a(1.0f)
    {
    }

    Color::Color(float r, float g, float b, float a)
      : r(r)
      , g(g)
      , b(b)
      , a(a)
    {
    }

    Color::~Color() {}

    Color Color::fromSRGB(float r, float g, float b, float a)
    {
        return Color(static_cast<float>(srgbToLinear(r)), static_cast<float>(srgbToLinear(g)), static_cast<float>(srgbToLinear(b)), a);
    }

    Color Color::fromHex(const std::string& hex)
    {
        size_t start       = hex.front() == '#' ? 1 : 0;
        float  channels[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
        for (size_t i = 0; i < 4 && start + i * 2 + 2 <= hex.size(); i++)
        {
            channels[i] = std::stoi(hex.substr(start + i * 2, 2), nullptr, 16) / 255.0f;
        }
        return fromSRGB(channels[0], channels[1], channels[2], channels[3]);
    }

    glm::vec4 Color::toSRGB() const
    {
        return glm::vec4(static_cast<float>(linearToSRGB(r)), static_cast<float>(linearToSRGB(g)), static_cast<float>(linearToSRGB(b)), a);
    }

    Color Color::mix(const Color& from, const Color& to, double t, ColorInterpolation space)
    {
        std::vector<glm::dvec4> channels = { from.toSpace(space), to.toSpace(space) };
        resolveHues(channels, space);
        return fromSpace(glm::mix(channels[0], channels[1], t), space);
    }

    glm::dvec4 Color::toSpace(ColorInterpolation space) const
    {
        glm::dvec3 linear(r, g, b);
        glm::dvec3 encoded(linearToSRGB(r), linearToSRGB(g), linearToSRGB(b));
        switch (space)
        {
            case ColorInterpolation::SRGB:
                return glm::dvec4(encoded, a);
            case ColorInterpolation::HSV:
                return glm::dvec4(rgbToHSV(encoded), a);
            case ColorInterpolation::HSL:
                return glm::dvec4(rgbToHSL(encoded), a);
            case ColorInterpolation::Oklab:
                return glm::dvec4(linearToOklab(linear), a);
            case ColorInterpolation::Oklch:
                return glm::dvec4(oklabToOklch(linearToOklab(linear)), a);
            default:
                return glm::dvec4(linear, a);
        }
    }

    Color Color::fromSpace(const glm::dvec4& channels, ColorInterpolation space)
    {
        glm::dvec3 rgb(channels);
        bool       encoded = true;
        switch (space)
        {
            case ColorInterpolation::HSV:
                rgb = hsvToRGB(rgb);
                break;
            case ColorInterpolation::HSL:
                rgb = hslToRGB(rgb);
                break;
            case ColorInterpolation::Oklab:
                rgb     = oklabToLinear(rgb);
                encoded = false;
                break;
            case ColorInterpolation::Oklch:
                rgb     = oklabToLinear(oklchToOklab(rgb));
                encoded = false;
                break;
            case ColorInterpolation::LinearRGB:
                encoded = false;
                break;
            default:
                break;
        }

        rgb = glm::clamp(rgb, 0.0, 1.0);
        if (encoded)
        {
            rgb = glm::dvec3(srgbToLinear(rgb.x), srgbToLinear(rgb.y), srgbToLinear(rgb.z));
        }
        return Color(static_cast<float>(rgb.x), static_cast<float>(rgb.y), static_cast<float>(rgb.z), static_cast<float>(glm::clamp(channels.w, 0.0, 1.0)));
    }

    int Color::getHueChannel(ColorInterpolation space)
    {
        switch (space)
        {
            case ColorInterpolation::HSV:
            case ColorInterpolation::HSL:
                return 0;
            case ColorInterpolation::Oklch:
                return 2;
            default:
                return -1;
        }
    }

    void Color::resolveHues(std::vector<glm::dvec4>& channels, ColorInterpolation space)
    {
        int hue = getHueChannel(space);
        if (hue < 0)
        {
            return;
        }

        size_t count = channels.size();
        for (size_t i = count - 1; i > 0; i--)
        {
            if (std::isnan(channels[i - 1][hue]))
            {
                channels[i - 1][hue] = channels[i][hue];
            }
        }
        if (std::isnan(channels[0][hue]))
        {
            channels[0][hue] = 0.0;
        }
        for (size_t i = 1; i < count; i++)
        {
            if (std::isnan(channels[i][hue]))
            {
                channels[i][hue] = channels[i - 1][hue];
            }
            double delta     = std::remainder(channels[i][hue] - channels[i - 1][hue], 360.0);
            channels[i][hue] = channels[i - 1][hue] + delta;
        }
    }

    nlohmann::json Color::toJson() const
    {
        return nlohmann::json::array({ r, g, b, a });
    }

    Color Color::fromJson(const nlohmann::json& json)
    {
        return Color(json.at(0).get<float>(), json.at(1).get<float>(), json.at(2).get<float>(), json.at(3).get<float>());
    }

    double Color::linearToSRGB(double value)
    {
        value = std::clamp(value, 0.0, 1.0);
        return value <= 0.0031308 ? value * 12.92 : 1.055 * std::pow(value, 1.0 / 2.4) - 0.055;
    }

    double Color::srgbToLinear(double value)
    {
        return value <= 0.04045 ? value / 12.92 : std::pow((value + 0.055) / 1.055, 2.4);
    }

    double Color::wrapHue(double hue)
    {
        hue = std::fmod(hue, 360.0);
        return hue < 0.0 ? hue + 360.0 : hue;
    }

    glm::dvec3 Color::hueToRGB(double hue, double chroma, double offset)
    {
        double     sector = wrapHue(hue) / 60.0;
        double     x      = chroma * (1.0 - std::abs(std::fmod(sector, 2.0) - 1.0));
        glm::dvec3 rgb(0.0);
        switch (static_cast<int>(sector))
        {
            case 0:
                rgb = glm::dvec3(chroma, x, 0.0);
                break;
            case 1:
                rgb = glm::dvec3(x, chroma, 0.0);
                break;
            case 2:
                rgb = glm::dvec3(0.0, chroma, x);
                break;
            case 3:
                rgb = glm::dvec3(0.0, x, chroma);
                break;
            case 4:
                rgb = glm::dvec3(x, 0.0, chroma);
                break;
            default:
                rgb = glm::dvec3(chroma, 0.0, x);
                break;
        }
        return rgb + offset;
    }

    glm::dvec3 Color::rgbToHSV(const glm::dvec3& rgb)
    {
        double maxValue = std::max({ rgb.x, rgb.y, rgb.z });
        double minValue = std::min({ rgb.x, rgb.y, rgb.z });
        double delta    = maxValue - minValue;
        double nan      = std::numeric_limits<double>::quiet_NaN();
        if (delta < 1e-6)
        {
            return glm::dvec3(nan, 0.0, maxValue);
        }

        double hue = 0.0;
        if (maxValue == rgb.x)
        {
            hue = std::fmod((rgb.y - rgb.z) / delta, 6.0);
        }
        else if (maxValue == rgb.y)
        {
            hue = (rgb.z - rgb.x) / delta + 2.0;
        }
        else
        {
            hue = (rgb.x - rgb.y) / delta + 4.0;
        }
        return glm::dvec3(wrapHue(hue * 60.0), delta / maxValue, maxValue);
    }

    glm::dvec3 Color::hsvToRGB(const glm::dvec3& hsv)
    {
        double chroma = hsv.z * hsv.y;
        return hueToRGB(hsv.x, chroma, hsv.z - chroma);
    }

    glm::dvec3 Color::rgbToHSL(const glm::dvec3& rgb)
    {
        glm::dvec3 hsv       = rgbToHSV(rgb);
        double     minValue  = std::min({ rgb.x, rgb.y, rgb.z });
        double     lightness = (hsv.z + minValue) * 0.5;
        double     denom     = 1.0 - std::abs(2.0 * lightness - 1.0);
        double     chroma    = hsv.z - minValue;
        return glm::dvec3(hsv.x, chroma < 1e-6 ? 0.0 : chroma / denom, lightness);
    }

    glm::dvec3 Color::hslToRGB(const glm::dvec3& hsl)
    {
        double chroma = (1.0 - std::abs(2.0 * hsl.z - 1.0)) * hsl.y;
        return hueToRGB(hsl.x, chroma, hsl.z - chroma * 0.5);
    }

    glm::dvec3 Color::linearToOklab(const glm::dvec3& rgb)
    {
        double l = std::cbrt(0.4122214708 * rgb.x + 0.5363325363 * rgb.y + 0.0514459929 * rgb.z);
        double m = std::cbrt(0.2119034982 * rgb.x + 0.6806995451 * rgb.y + 0.1073969566 * rgb.z);
        double s = std::cbrt(0.0883024619 * rgb.x + 0.2817188376 * rgb.y + 0.6299787005 * rgb.z);
        return glm::dvec3(0.2104542553 * l + 0.7936177850 * m - 0.0040720468 * s, 1.9779984951 * l - 2.4285922050 * m + 0.4505937099 * s, 0.0259040371 * l + 0.7827717662 * m - 0.8086757660 * s);
    }

    glm::dvec3 Color::oklabToLinear(const glm::dvec3& lab)
    {
        double l = lab.x + 0.3963377774 * lab.y + 0.2158037573 * lab.z;
        double m = lab.x - 0.1055613458 * lab.y - 0.0638541728 * lab.z;
        double s = lab.x - 0.0894841775 * lab.y - 1.2914855480 * lab.z;
        l        = l * l * l;
        m        = m * m * m;
        s        = s * s * s;
        return glm::dvec3(4.0767416621 * l - 3.3077115913 * m + 0.2309699292 * s, -1.2684380046 * l + 2.6097574011 * m - 0.3413193965 * s, -0.0041960863 * l - 0.7034186147 * m + 1.7076147010 * s);
    }

    glm::dvec3 Color::oklabToOklch(const glm::dvec3& lab)
    {
        double chroma = std::hypot(lab.y, lab.z);
        double hue    = chroma < 1e-4 ? std::numeric_limits<double>::quiet_NaN() : wrapHue(glm::degrees(std::atan2(lab.z, lab.y)));
        return glm::dvec3(lab.x, chroma, hue);
    }

    glm::dvec3 Color::oklchToOklab(const glm::dvec3& lch)
    {
        double radians = glm::radians(lch.z);
        return glm::dvec3(lch.x, lch.y * std::cos(radians), lch.y * std::sin(radians));
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("InterpolationColor/HexAndSRGBRoundTrip")
{
    CADacomb::Interpolation::Color color = CADacomb::Interpolation::Color::fromHex("#FF8000");
    glm::vec4                      srgb  = color.toSRGB();

    CHECK(srgb.r == Catch::Approx(1.0f));
    CHECK(srgb.g == Catch::Approx(128.0f / 255.0f).margin(1e-4));
    CHECK(srgb.b == Catch::Approx(0.0f).margin(1e-6));
    CHECK(srgb.a == Catch::Approx(1.0f));
    CHECK(CADacomb::Interpolation::Color::fromHex("00000080").a == Catch::Approx(128.0f / 255.0f));
}

TEST_CASE("InterpolationColor/JsonRoundTrip")
{
    CADacomb::Interpolation::Color color(0.1f, 0.2f, 0.3f, 0.4f);
    CADacomb::Interpolation::Color loaded = CADacomb::Interpolation::Color::fromJson(color.toJson());

    CHECK(loaded.r == Catch::Approx(0.1f));
    CHECK(loaded.g == Catch::Approx(0.2f));
    CHECK(loaded.b == Catch::Approx(0.3f));
    CHECK(loaded.a == Catch::Approx(0.4f));
}

TEST_CASE("InterpolationColor/SpaceConversionsRoundTrip")
{
    CADacomb::Interpolation::Color              color(0.2f, 0.5f, 0.8f, 0.7f);
    CADacomb::Interpolation::ColorInterpolation spaces[] = { CADacomb::Interpolation::ColorInterpolation::LinearRGB, CADacomb::Interpolation::ColorInterpolation::SRGB,
                                                             CADacomb::Interpolation::ColorInterpolation::HSV,       CADacomb::Interpolation::ColorInterpolation::HSL,
                                                             CADacomb::Interpolation::ColorInterpolation::Oklab,     CADacomb::Interpolation::ColorInterpolation::Oklch };
    for (CADacomb::Interpolation::ColorInterpolation space : spaces)
    {
        CADacomb::Interpolation::Color result = CADacomb::Interpolation::Color::fromSpace(color.toSpace(space), space);
        CHECK(result.r == Catch::Approx(color.r).margin(1e-4));
        CHECK(result.g == Catch::Approx(color.g).margin(1e-4));
        CHECK(result.b == Catch::Approx(color.b).margin(1e-4));
        CHECK(result.a == Catch::Approx(color.a).margin(1e-6));
    }
}

TEST_CASE("InterpolationColor/MixLinearRGBMidpoint")
{
    CADacomb::Interpolation::Color result =
      CADacomb::Interpolation::Color::mix(CADacomb::Interpolation::Color(0, 0, 0, 0), CADacomb::Interpolation::Color(1, 1, 1, 1), 0.5, CADacomb::Interpolation::ColorInterpolation::LinearRGB);

    CHECK(result.r == Catch::Approx(0.5f));
    CHECK(result.a == Catch::Approx(0.5f));
}

TEST_CASE("InterpolationColor/MixSRGBIsBrighterThanLinear")
{
    CADacomb::Interpolation::Color black(0, 0, 0, 1);
    CADacomb::Interpolation::Color white(1, 1, 1, 1);

    CHECK(CADacomb::Interpolation::Color::mix(black, white, 0.5, CADacomb::Interpolation::ColorInterpolation::SRGB).r > 0.2f);
}

TEST_CASE("InterpolationColor/HueMixTakesShortestPath")
{
    CADacomb::Interpolation::Color red     = CADacomb::Interpolation::Color::fromSRGB(1.0f, 0.0f, 0.1f);
    CADacomb::Interpolation::Color orange  = CADacomb::Interpolation::Color::fromSRGB(1.0f, 0.5f, 0.0f);
    CADacomb::Interpolation::Color blended = CADacomb::Interpolation::Color::mix(red, orange, 0.5, CADacomb::Interpolation::ColorInterpolation::HSV);

    CHECK(blended.toSRGB().b < 0.2f);
    CHECK(blended.toSRGB().r > 0.9f);
}

TEST_CASE("InterpolationColor/AchromaticHueIsTakenFromOtherColor")
{
    CADacomb::Interpolation::Color gray    = CADacomb::Interpolation::Color::fromSRGB(0.5f, 0.5f, 0.5f);
    CADacomb::Interpolation::Color blue    = CADacomb::Interpolation::Color::fromSRGB(0.0f, 0.0f, 1.0f);
    CADacomb::Interpolation::Color blended = CADacomb::Interpolation::Color::mix(gray, blue, 0.5, CADacomb::Interpolation::ColorInterpolation::HSV);

    CHECK(blended.b > blended.r);
    CHECK(blended.b > blended.g);
}
#endif