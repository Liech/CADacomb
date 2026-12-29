#pragma once

#include <string>

namespace CADacomb::Render
{
    class RenderHelper final
    {
      public:
        RenderHelper();
        virtual ~RenderHelper();

        std::string name() const;
    };
}
