#pragma once

#include "CADacomb/Math/Interpolation/Color.h"

#include <cstddef>
#include <nlohmann/json.hpp>
#include <vector>

namespace CADacomb::Interpolation
{
    class ColorGradient;
}

namespace CADacomb::Interpolation
{
    // Indexed lookup table mapping integer indices to linear RGBA Colors.
    class ColorTable final
    {
      public:
        ColorTable();
        explicit ColorTable(const std::vector<Color>& colorsInput);
        virtual ~ColorTable();

        static ColorTable fromGradient(const ColorGradient& gradient, size_t entryCount);

        const std::vector<Color>& getColors() const;
        void                      setColors(const std::vector<Color>& newColors);

        Color  getColor(size_t index) const;
        void   setColor(size_t index, const Color& color);
        size_t getSize() const;
        bool   isEmpty() const;
        void   clear();

        nlohmann::json    toJson() const;
        static ColorTable fromJson(const nlohmann::json& json);

      private:
        std::vector<Color> colors;
    };
}
