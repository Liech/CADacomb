#pragma once

namespace CADacomb::CAD
{
    // Mode controlling how CurveSplitter partitions an input curve into sub-curves.
    enum class CurveSplitMode
    {
        FixedCount,
        Distance
    };
}
