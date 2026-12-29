#pragma once

#include "CADacomb/Math/Interpolation/ColorInterpolation.h"

#include <glm/glm.hpp>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace CADacomb::Interpolation
{
    // RGBA color in linear float space, components in [0,1]. Blending happens in a selectable color space.
    class Color final
    {
      public:
        Color();
        Color(float r, float g, float b, float a = 1.0f);
        virtual ~Color();

        static Color fromSRGB(float r, float g, float b, float a = 1.0f);
        static Color fromHex(const std::string& hex);
        glm::vec4    toSRGB() const;

        static Color mix(const Color& from, const Color& to, double t, ColorInterpolation space);

        glm::dvec4   toSpace(ColorInterpolation space) const;
        static Color fromSpace(const glm::dvec4& channels, ColorInterpolation space);
        static int   getHueChannel(ColorInterpolation space);
        static void  resolveHues(std::vector<glm::dvec4>& channels, ColorInterpolation space);

        nlohmann::json toJson() const;
        static Color   fromJson(const nlohmann::json& json);

        float r;
        float g;
        float b;
        float a;

      private:
        static double     linearToSRGB(double value);
        static double     srgbToLinear(double value);
        static double     wrapHue(double hue);
        static glm::dvec3 hueToRGB(double hue, double chroma, double offset);
        static glm::dvec3 rgbToHSV(const glm::dvec3& rgb);
        static glm::dvec3 hsvToRGB(const glm::dvec3& hsv);
        static glm::dvec3 rgbToHSL(const glm::dvec3& rgb);
        static glm::dvec3 hslToRGB(const glm::dvec3& hsl);
        static glm::dvec3 linearToOklab(const glm::dvec3& rgb);
        static glm::dvec3 oklabToLinear(const glm::dvec3& lab);
        static glm::dvec3 oklabToOklch(const glm::dvec3& lab);
        static glm::dvec3 oklchToOklab(const glm::dvec3& lch);
    };
}