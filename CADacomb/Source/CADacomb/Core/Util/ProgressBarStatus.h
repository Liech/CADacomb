#pragma once

#include <cstddef>
#include <string>

namespace CADacomb
{
    struct ProgressBarStatus
    {
        size_t      current;
        size_t      max;
        std::string message;
    };
}
