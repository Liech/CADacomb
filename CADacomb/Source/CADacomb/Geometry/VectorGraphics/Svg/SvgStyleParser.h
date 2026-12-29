#pragma once

#include <glm/glm.hpp>
#include <map>
#include <string>

namespace CADacomb::VectorGraphics
{
    class SvgXmlNode;
    class VectorStyle;
}

namespace CADacomb::VectorGraphics
{
    // Parses SVG style attributes, colors, and 2D transform matrices.
    class SvgStyleParser final
    {
      public:
        SvgStyleParser();
        virtual ~SvgStyleParser();

        static VectorStyle                        parseStyle(const SvgXmlNode& node, const VectorStyle& inheritedStyle);
        static std::map<std::string, std::string> parseInlineStyle(const std::string& styleStr);
        static bool                               parseColor(const std::string& colorStr, glm::u8vec4& outColor, bool& isNone);
        static glm::dmat3                         parseTransform(const std::string& transformStr);
        static std::string                        trim(const std::string& text);
        static std::string                        toLower(const std::string& text);
    };
}
