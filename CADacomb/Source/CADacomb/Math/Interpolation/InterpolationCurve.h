#pragma once

namespace CADacomb::Interpolation
{
    // Shape of the transition between two neighbouring gradient stops. MonotoneCubic never overshoots the stop values, CatmullRom may.
    enum class InterpolationCurve
    {
        Step,
        Linear,
        Smoothstep,
        Smootherstep,
        EaseIn,
        EaseOut,
        EaseInOut,
        MonotoneCubic,
        CatmullRom
    };
}