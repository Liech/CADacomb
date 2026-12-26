#pragma once

#include <cstddef>
#include <cstdint>

namespace CADacomb
{
    struct DefragmentationBufferSpan
    {
        size_t   offset        = 0;
        size_t   count         = 0;
        size_t   packageId     = 0;
        uint32_t prevInPackage = UINT32_MAX;
        uint32_t nextInPackage = UINT32_MAX;
    };
}
