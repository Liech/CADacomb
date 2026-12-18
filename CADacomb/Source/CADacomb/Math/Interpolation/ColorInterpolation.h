#pragma once

namespace CADacomb::Interpolation
{
    // Color space in which colors are blended. Hue based spaces blend along the shortest hue path.
    enum class ColorInterpolation
    {
        LinearRGB,
        SRGB,
        HSV,
        HSL,
        Oklab,
        Oklch
    };
}