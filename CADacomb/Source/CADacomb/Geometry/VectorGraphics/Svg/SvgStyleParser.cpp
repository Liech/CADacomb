#include "CADacomb/Geometry/VectorGraphics/Svg/SvgStyleParser.h"

#include "CADacomb/Geometry/VectorGraphics/Svg/SvgPathParser.h"
#include "CADacomb/Geometry/VectorGraphics/Data/VectorStyle.h"
#include "CADacomb/Geometry/VectorGraphics/Svg/SvgXmlNode.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <vector>

namespace CADacomb::VectorGraphics
{
    SvgStyleParser::SvgStyleParser() {}

    SvgStyleParser::~SvgStyleParser() {}

    VectorStyle SvgStyleParser::parseStyle(const SvgXmlNode& node, const VectorStyle& inheritedStyle)
    {
        VectorStyle                        style       = inheritedStyle;
        std::map<std::string, std::string> inlineStyle = parseInlineStyle(node.getAttribute("style"));

        auto getProp = [&](const std::string& name, std::string& outValue) -> bool
        {
            auto it = inlineStyle.find(name);
            if (it != inlineStyle.end())
            {
                outValue = it->second;
                return true;
            }
            if (node.hasAttribute(name))
            {
                outValue = node.getAttribute(name);
                return true;
            }
            return false;
        };

        std::string value;
        if (getProp("fill", value))
        {
            glm::u8vec4 color(0, 0, 0, 255);
            bool        isNone = false;
            if (parseColor(value, color, isNone))
            {
                style.setHasFill(!isNone);
                if (!isNone)
                {
                    style.setFillColor(color);
                }
            }
        }

        if (getProp("fill-opacity", value))
        {
            double      alpha = std::clamp(SvgPathParser::parseLength(value, 1.0), 0.0, 1.0);
            glm::u8vec4 c     = style.getFillColor();
            c.a               = static_cast<uint8_t>(std::round(alpha * 255.0));
            style.setFillColor(c);
        }

        if (getProp("fill-rule", value))
        {
            std::string lower = toLower(trim(value));
            if (lower == "evenodd")
            {
                style.setFillRule(VectorFillRule::EvenOdd);
            }
            else if (lower == "nonzero")
            {
                style.setFillRule(VectorFillRule::NonZero);
            }
        }

        if (getProp("stroke", value))
        {
            glm::u8vec4 color(0, 0, 0, 255);
            bool        isNone = false;
            if (parseColor(value, color, isNone))
            {
                style.setHasStroke(!isNone);
                if (!isNone)
                {
                    style.setStrokeColor(color);
                }
            }
        }

        if (getProp("stroke-opacity", value))
        {
            double      alpha = std::clamp(SvgPathParser::parseLength(value, 1.0), 0.0, 1.0);
            glm::u8vec4 c     = style.getStrokeColor();
            c.a               = static_cast<uint8_t>(std::round(alpha * 255.0));
            style.setStrokeColor(c);
        }

        if (getProp("stroke-width", value))
        {
            style.setStrokeWidth(std::max(0.0, SvgPathParser::parseLength(value, 1.0)));
        }

        if (getProp("opacity", value))
        {
            style.setOpacity(std::clamp(SvgPathParser::parseLength(value, 1.0), 0.0, 1.0));
        }

        return style;
    }

    std::map<std::string, std::string> SvgStyleParser::parseInlineStyle(const std::string& styleStr)
    {
        std::map<std::string, std::string> props;
        size_t                             pos = 0;
        while (pos < styleStr.size())
        {
            size_t semi = styleStr.find(';', pos);
            if (semi == std::string::npos)
            {
                semi = styleStr.size();
            }
            std::string entry = styleStr.substr(pos, semi - pos);
            size_t      colon = entry.find(':');
            if (colon != std::string::npos)
            {
                std::string key = toLower(trim(entry.substr(0, colon)));
                std::string val = trim(entry.substr(colon + 1));
                if (!key.empty())
                {
                    props[key] = val;
                }
            }
            pos = semi + 1;
        }
        return props;
    }

    bool SvgStyleParser::parseColor(const std::string& colorStr, glm::u8vec4& outColor, bool& isNone)
    {
        std::string s = toLower(trim(colorStr));
        isNone        = false;
        if (s.empty() || s == "none")
        {
            isNone = true;
            return true;
        }
        if (s == "transparent")
        {
            outColor = glm::u8vec4(0, 0, 0, 0);
            return true;
        }

        if (s[0] == '#')
        {
            auto hexVal = [](char c) -> int
            {
                if (c >= '0' && c <= '9')
                {
                    return c - '0';
                }
                if (c >= 'a' && c <= 'f')
                {
                    return 10 + (c - 'a');
                }
                return -1;
            };

            if (s.size() == 4)
            {
                int r = hexVal(s[1]);
                int g = hexVal(s[2]);
                int b = hexVal(s[3]);
                if (r >= 0 && g >= 0 && b >= 0)
                {
                    outColor = glm::u8vec4(r * 17, g * 17, b * 17, 255);
                    return true;
                }
            }
            else if (s.size() == 7)
            {
                int r1 = hexVal(s[1]);
                int r2 = hexVal(s[2]);
                int g1 = hexVal(s[3]);
                int g2 = hexVal(s[4]);
                int b1 = hexVal(s[5]);
                int b2 = hexVal(s[6]);
                if (r1 >= 0 && r2 >= 0 && g1 >= 0 && g2 >= 0 && b1 >= 0 && b2 >= 0)
                {
                    outColor = glm::u8vec4(r1 * 16 + r2, g1 * 16 + g2, b1 * 16 + b2, 255);
                    return true;
                }
            }
            return false;
        }

        if (s.rfind("rgb(", 0) == 0 || s.rfind("rgba(", 0) == 0)
        {
            size_t openParen  = s.find('(');
            size_t closeParen = s.find(')');
            if (openParen != std::string::npos && closeParen != std::string::npos && closeParen > openParen)
            {
                std::vector<double> vals = SvgPathParser::parseNumberList(s.substr(openParen + 1, closeParen - openParen - 1));
                if (vals.size() >= 3)
                {
                    uint8_t r = static_cast<uint8_t>(std::clamp(std::round(vals[0]), 0.0, 255.0));
                    uint8_t g = static_cast<uint8_t>(std::clamp(std::round(vals[1]), 0.0, 255.0));
                    uint8_t b = static_cast<uint8_t>(std::clamp(std::round(vals[2]), 0.0, 255.0));
                    uint8_t a = 255;
                    if (vals.size() >= 4)
                    {
                        double alpha = vals[3] <= 1.0 ? vals[3] * 255.0 : vals[3];
                        a            = static_cast<uint8_t>(std::clamp(std::round(alpha), 0.0, 255.0));
                    }
                    outColor = glm::u8vec4(r, g, b, a);
                    return true;
                }
            }
            return false;
        }

        static const std::map<std::string, glm::u8vec4> namedColors = {
            {   "black",   glm::u8vec4(0,   0,   0, 255) },
            {   "white", glm::u8vec4(255, 255, 255, 255) },
            {     "red", glm::u8vec4(255,   0,   0, 255) },
            {   "green",   glm::u8vec4(0, 128,   0, 255) },
            {    "lime",   glm::u8vec4(0, 255,   0, 255) },
            {    "blue",   glm::u8vec4(0,   0, 255, 255) },
            {  "yellow", glm::u8vec4(255, 255,   0, 255) },
            {    "cyan",   glm::u8vec4(0, 255, 255, 255) },
            {    "aqua",   glm::u8vec4(0, 255, 255, 255) },
            { "magenta", glm::u8vec4(255,   0, 255, 255) },
            { "fuchsia", glm::u8vec4(255,   0, 255, 255) },
            {    "gray", glm::u8vec4(128, 128, 128, 255) },
            {    "grey", glm::u8vec4(128, 128, 128, 255) },
            {  "silver", glm::u8vec4(192, 192, 192, 255) },
            {  "orange", glm::u8vec4(255, 165,   0, 255) },
            {  "purple", glm::u8vec4(128,   0, 128, 255) },
            {    "navy",   glm::u8vec4(0,   0, 128, 255) },
            {    "teal",   glm::u8vec4(0, 128, 128, 255) },
            {  "maroon", glm::u8vec4(128,   0,   0, 255) },
            {   "olive", glm::u8vec4(128, 128,   0, 255) }
        };

        auto it = namedColors.find(s);
        if (it != namedColors.end())
        {
            outColor = it->second;
            return true;
        }

        return false;
    }

    glm::dmat3 SvgStyleParser::parseTransform(const std::string& transformStr)
    {
        glm::dmat3       result(1.0);
        constexpr double pi  = 3.14159265358979323846;
        size_t           pos = 0;

        while (pos < transformStr.size())
        {
            while (pos < transformStr.size() && (std::isspace(static_cast<unsigned char>(transformStr[pos])) || transformStr[pos] == ','))
            {
                pos++;
            }
            if (pos >= transformStr.size())
            {
                break;
            }

            size_t nameStart = pos;
            while (pos < transformStr.size() && std::isalpha(static_cast<unsigned char>(transformStr[pos])))
            {
                pos++;
            }
            std::string funcName = toLower(transformStr.substr(nameStart, pos - nameStart));

            size_t openParen  = transformStr.find('(', pos);
            size_t closeParen = transformStr.find(')', openParen == std::string::npos ? pos : openParen);
            if (openParen == std::string::npos || closeParen == std::string::npos)
            {
                break;
            }

            std::vector<double> args = SvgPathParser::parseNumberList(transformStr.substr(openParen + 1, closeParen - openParen - 1));
            pos                      = closeParen + 1;

            glm::dmat3 m(1.0);
            if (funcName == "matrix" && args.size() >= 6)
            {
                m[0][0] = args[0];
                m[0][1] = args[1];
                m[1][0] = args[2];
                m[1][1] = args[3];
                m[2][0] = args[4];
                m[2][1] = args[5];
            }
            else if (funcName == "translate" && !args.empty())
            {
                m[2][0] = args[0];
                m[2][1] = args.size() >= 2 ? args[1] : 0.0;
            }
            else if (funcName == "scale" && !args.empty())
            {
                m[0][0] = args[0];
                m[1][1] = args.size() >= 2 ? args[1] : args[0];
            }
            else if (funcName == "rotate" && !args.empty())
            {
                double rad = args[0] * (pi / 180.0);
                double c   = std::cos(rad);
                double s   = std::sin(rad);
                m[0][0]    = c;
                m[0][1]    = s;
                m[1][0]    = -s;
                m[1][1]    = c;
                if (args.size() >= 3)
                {
                    glm::dmat3 t1(1.0);
                    t1[2][0] = args[1];
                    t1[2][1] = args[2];
                    glm::dmat3 t2(1.0);
                    t2[2][0] = -args[1];
                    t2[2][1] = -args[2];
                    m        = t1 * m * t2;
                }
            }
            else if (funcName == "skewx" && !args.empty())
            {
                m[1][0] = std::tan(args[0] * (pi / 180.0));
            }
            else if (funcName == "skewy" && !args.empty())
            {
                m[0][1] = std::tan(args[0] * (pi / 180.0));
            }

            result = result * m;
        }

        return result;
    }

    std::string SvgStyleParser::trim(const std::string& text)
    {
        size_t start = 0;
        while (start < text.size() && std::isspace(static_cast<unsigned char>(text[start])))
        {
            start++;
        }
        size_t end = text.size();
        while (end > start && std::isspace(static_cast<unsigned char>(text[end - 1])))
        {
            end--;
        }
        return text.substr(start, end - start);
    }

    std::string SvgStyleParser::toLower(const std::string& text)
    {
        std::string result = text;
        for (char& c : result)
        {
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        }
        return result;
    }
}
