#pragma once

#include "CADacomb/Geometry/VectorGraphics/Data/Path/VectorPath.h"
#include "CADacomb/Geometry/VectorGraphics/Data/VectorGraphics.h"
#include "CADacomb/Geometry/VectorGraphics/Data/VectorStyle.h"
#include "CADacomb/Geometry/VectorGraphics/Svg/SvgXmlNode.h"

#include <memory>
#include <string>

namespace CADacomb::VectorGraphics
{
    // Zero-dependency parser loading SVG files or strings into a VectorGraphics document.
    class SvgReader
    {
      public:
        SvgReader();
        virtual ~SvgReader();

        static VectorGraphics loadFromFile(const std::string& filePath);
        static VectorGraphics loadFromString(const std::string& svgContent);

      private:
        static std::shared_ptr<VectorElement> convertNode(const SvgXmlNode& node, const VectorStyle& inheritedStyle);
        static std::shared_ptr<VectorPath>    parsePathElement(const SvgXmlNode& node, const VectorStyle& style);
        static std::shared_ptr<VectorPath>    parseRectElement(const SvgXmlNode& node, const VectorStyle& style);
        static std::shared_ptr<VectorPath>    parseCircleElement(const SvgXmlNode& node, const VectorStyle& style);
        static std::shared_ptr<VectorPath>    parseEllipseElement(const SvgXmlNode& node, const VectorStyle& style);
        static std::shared_ptr<VectorPath>    parseLineElement(const SvgXmlNode& node, const VectorStyle& style);
        static std::shared_ptr<VectorPath>    parsePolyElement(const SvgXmlNode& node, const VectorStyle& style, bool closed);
        static std::shared_ptr<VectorElement> parseTextElement(const SvgXmlNode& node, const VectorStyle& style);
        static std::string                    collectTextContent(const SvgXmlNode& node);
    };
}
