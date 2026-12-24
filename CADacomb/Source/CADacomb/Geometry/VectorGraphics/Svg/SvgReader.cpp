#include "CADacomb/Geometry/VectorGraphics/Svg/SvgReader.h"

#include "CADacomb/Geometry/VectorGraphics/Data/VectorGroup.h"
#include "CADacomb/Geometry/VectorGraphics/Data/Path/VectorPath.h"
#include "CADacomb/Geometry/VectorGraphics/Data/VectorStyle.h"
#include "CADacomb/Geometry/VectorGraphics/Svg/SvgXmlNode.h"
#include "CADacomb/Geometry/VectorGraphics/Data/VectorText.h"
#include "CADacomb/Geometry/VectorGraphics/Svg/SvgPathParser.h"
#include "CADacomb/Geometry/VectorGraphics/Svg/SvgStyleParser.h"
#include "CADacomb/Geometry/VectorGraphics/Svg/SvgXmlParser.h"

#include <algorithm>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace CADacomb::VectorGraphics
{
    SvgReader::SvgReader() {}

    SvgReader::~SvgReader() {}

    VectorGraphics SvgReader::loadFromFile(const std::string& filePath)
    {
        std::ifstream file(filePath, std::ios::binary);
        if (!file.is_open())
        {
            throw std::runtime_error("Failed to open SVG file: " + filePath);
        }

        std::ostringstream buffer;
        buffer << file.rdbuf();
        return loadFromString(buffer.str());
    }

    VectorGraphics SvgReader::loadFromString(const std::string& svgContent)
    {
        VectorGraphics              document;
        std::shared_ptr<SvgXmlNode> root = SvgXmlParser::parseRoot(svgContent);
        if (!root)
        {
            return document;
        }

        if (root->hasAttribute("viewBox"))
        {
            std::vector<double> vb = SvgPathParser::parseNumberList(root->getAttribute("viewBox"));
            if (vb.size() >= 4 && vb[2] > 0.0 && vb[3] > 0.0)
            {
                document.setViewBox(glm::dvec2(vb[0], vb[1]), glm::dvec2(vb[2], vb[3]));
            }
        }
        else if (root->hasAttribute("width") && root->hasAttribute("height"))
        {
            double w = SvgPathParser::parseLength(root->getAttribute("width"), 0.0);
            double h = SvgPathParser::parseLength(root->getAttribute("height"), 0.0);
            if (w > 0.0 && h > 0.0)
            {
                document.setViewBox(glm::dvec2(0.0, 0.0), glm::dvec2(w, h));
            }
        }

        VectorStyle rootStyle = SvgStyleParser::parseStyle(*root, VectorStyle());
        for (const std::shared_ptr<SvgXmlNode>& child : root->getChildren())
        {
            std::shared_ptr<VectorElement> element = convertNode(*child, rootStyle);
            if (element)
            {
                document.addElement(element);
            }
        }

        return document;
    }

    std::shared_ptr<VectorElement> SvgReader::convertNode(const SvgXmlNode& node, const VectorStyle& inheritedStyle)
    {
        std::string tag = SvgStyleParser::toLower(node.getTagName());
        if (tag == "defs" || tag == "metadata" || tag == "title" || tag == "desc" || tag == "style" || tag == "filter" || tag == "lineargradient" || tag == "radialgradient" || tag == "clippath" ||
            tag == "mask" || tag == "namedview")
        {
            return nullptr;
        }

        VectorStyle style = SvgStyleParser::parseStyle(node, inheritedStyle);
        glm::dmat3  transform(1.0);
        if (node.hasAttribute("transform"))
        {
            transform = SvgStyleParser::parseTransform(node.getAttribute("transform"));
        }

        std::shared_ptr<VectorElement> element;
        if (tag == "g" || tag == "svg")
        {
            auto group = std::make_shared<VectorGroup>();
            group->setId(node.getAttribute("id"));
            group->setTransform(transform);
            group->setStyle(style);
            for (const std::shared_ptr<SvgXmlNode>& child : node.getChildren())
            {
                std::shared_ptr<VectorElement> childElem = convertNode(*child, style);
                if (childElem)
                {
                    group->addChild(childElem);
                }
            }
            if (!group->isEmpty())
            {
                element = group;
            }
        }
        else if (tag == "path")
        {
            element = parsePathElement(node, style);
        }
        else if (tag == "rect")
        {
            element = parseRectElement(node, style);
        }
        else if (tag == "circle")
        {
            element = parseCircleElement(node, style);
        }
        else if (tag == "ellipse")
        {
            element = parseEllipseElement(node, style);
        }
        else if (tag == "line")
        {
            element = parseLineElement(node, style);
        }
        else if (tag == "polyline")
        {
            element = parsePolyElement(node, style, false);
        }
        else if (tag == "polygon")
        {
            element = parsePolyElement(node, style, true);
        }
        else if (tag == "text")
        {
            element = parseTextElement(node, style);
        }

        if (element)
        {
            element->setId(node.getAttribute("id"));
            element->setTransform(transform);
            element->setStyle(style);
        }

        return element;
    }

    std::shared_ptr<VectorPath> SvgReader::parsePathElement(const SvgXmlNode& node, const VectorStyle& style)
    {
        auto path = std::make_shared<VectorPath>();
        path->setStyle(style);
        if (node.hasAttribute("d"))
        {
            SvgPathParser::parsePathData(node.getAttribute("d"), *path);
        }
        if (path->isEmpty())
        {
            return nullptr;
        }
        return path;
    }

    std::shared_ptr<VectorPath> SvgReader::parseRectElement(const SvgXmlNode& node, const VectorStyle& style)
    {
        double x  = SvgPathParser::parseLength(node.getAttribute("x"), 0.0);
        double y  = SvgPathParser::parseLength(node.getAttribute("y"), 0.0);
        double w  = SvgPathParser::parseLength(node.getAttribute("width"), 0.0);
        double h  = SvgPathParser::parseLength(node.getAttribute("height"), 0.0);
        double rx = SvgPathParser::parseLength(node.getAttribute("rx"), 0.0);
        double ry = SvgPathParser::parseLength(node.getAttribute("ry"), rx);
        if (!node.hasAttribute("rx") && node.hasAttribute("ry"))
        {
            rx = ry;
        }
        if (w <= 0.0 || h <= 0.0)
        {
            return nullptr;
        }

        rx = std::clamp(rx, 0.0, w * 0.5);
        ry = std::clamp(ry, 0.0, h * 0.5);

        auto path = std::make_shared<VectorPath>();
        path->setStyle(style);

        if (rx <= 1e-6 || ry <= 1e-6)
        {
            VectorSubpath subpath(glm::dvec2(x, y));
            subpath.lineTo(glm::dvec2(x + w, y));
            subpath.lineTo(glm::dvec2(x + w, y + h));
            subpath.lineTo(glm::dvec2(x, y + h));
            subpath.close();
            path->addSubpath(subpath);
        }
        else
        {
            constexpr double kappa = 0.5522847498307936;
            double           kx    = rx * kappa;
            double           ky    = ry * kappa;

            VectorSubpath subpath(glm::dvec2(x + rx, y));
            subpath.lineTo(glm::dvec2(x + w - rx, y));
            subpath.cubicTo(glm::dvec2(x + w - rx + kx, y), glm::dvec2(x + w, y + ry - ky), glm::dvec2(x + w, y + ry));
            subpath.lineTo(glm::dvec2(x + w, y + h - ry));
            subpath.cubicTo(glm::dvec2(x + w, y + h - ry + ky), glm::dvec2(x + w - rx + kx, y + h), glm::dvec2(x + w - rx, y + h));
            subpath.lineTo(glm::dvec2(x + rx, y + h));
            subpath.cubicTo(glm::dvec2(x + rx - kx, y + h), glm::dvec2(x, y + h - ry + ky), glm::dvec2(x, y + h - ry));
            subpath.lineTo(glm::dvec2(x, y + ry));
            subpath.cubicTo(glm::dvec2(x, y + ry - ky), glm::dvec2(x + rx - kx, y), glm::dvec2(x + rx, y));
            subpath.close();
            path->addSubpath(subpath);
        }

        return path;
    }

    std::shared_ptr<VectorPath> SvgReader::parseCircleElement(const SvgXmlNode& node, const VectorStyle& style)
    {
        double cx = SvgPathParser::parseLength(node.getAttribute("cx"), 0.0);
        double cy = SvgPathParser::parseLength(node.getAttribute("cy"), 0.0);
        double r  = SvgPathParser::parseLength(node.getAttribute("r"), 0.0);
        if (r <= 0.0)
        {
            return nullptr;
        }

        auto path = std::make_shared<VectorPath>();
        path->setStyle(style);
        SvgPathParser::addEllipseSubpath(*path, cx, cy, r, r);
        return path;
    }

    std::shared_ptr<VectorPath> SvgReader::parseEllipseElement(const SvgXmlNode& node, const VectorStyle& style)
    {
        double cx = SvgPathParser::parseLength(node.getAttribute("cx"), 0.0);
        double cy = SvgPathParser::parseLength(node.getAttribute("cy"), 0.0);
        double rx = SvgPathParser::parseLength(node.getAttribute("rx"), 0.0);
        double ry = SvgPathParser::parseLength(node.getAttribute("ry"), 0.0);
        if (rx <= 0.0 || ry <= 0.0)
        {
            return nullptr;
        }

        auto path = std::make_shared<VectorPath>();
        path->setStyle(style);
        SvgPathParser::addEllipseSubpath(*path, cx, cy, rx, ry);
        return path;
    }

    std::shared_ptr<VectorPath> SvgReader::parseLineElement(const SvgXmlNode& node, const VectorStyle& style)
    {
        double x1 = SvgPathParser::parseLength(node.getAttribute("x1"), 0.0);
        double y1 = SvgPathParser::parseLength(node.getAttribute("y1"), 0.0);
        double x2 = SvgPathParser::parseLength(node.getAttribute("x2"), 0.0);
        double y2 = SvgPathParser::parseLength(node.getAttribute("y2"), 0.0);

        auto          path = std::make_shared<VectorPath>();
        VectorSubpath subpath(glm::dvec2(x1, y1));
        subpath.lineTo(glm::dvec2(x2, y2));
        path->setStyle(style);
        path->addSubpath(subpath);
        return path;
    }

    std::shared_ptr<VectorPath> SvgReader::parsePolyElement(const SvgXmlNode& node, const VectorStyle& style, bool closed)
    {
        std::vector<double> coords = SvgPathParser::parseNumberList(node.getAttribute("points"));
        if (coords.size() < 4)
        {
            return nullptr;
        }

        VectorSubpath subpath(glm::dvec2(coords[0], coords[1]));
        for (size_t i = 2; i + 1 < coords.size(); i += 2)
        {
            subpath.lineTo(glm::dvec2(coords[i], coords[i + 1]));
        }
        if (closed)
        {
            subpath.close();
        }

        auto path = std::make_shared<VectorPath>();
        path->setStyle(style);
        path->addSubpath(subpath);
        return path;
    }

    std::shared_ptr<VectorElement> SvgReader::parseTextElement(const SvgXmlNode& node, const VectorStyle& style)
    {
        auto textElem = std::make_shared<VectorText>();
        textElem->setStyle(style);
        textElem->setPosition(glm::dvec2(SvgPathParser::parseLength(node.getAttribute("x"), 0.0), SvgPathParser::parseLength(node.getAttribute("y"), 0.0)));
        textElem->setText(SvgStyleParser::trim(collectTextContent(node)));

        std::map<std::string, std::string> inlineStyle = SvgStyleParser::parseInlineStyle(node.getAttribute("style"));
        std::string                        fontFamily  = node.getAttribute("font-family");
        if (fontFamily.empty() && inlineStyle.find("font-family") != inlineStyle.end())
        {
            fontFamily = inlineStyle["font-family"];
        }
        textElem->setFontFamily(fontFamily);

        std::string fontSizeStr = node.getAttribute("font-size");
        if (fontSizeStr.empty() && inlineStyle.find("font-size") != inlineStyle.end())
        {
            fontSizeStr = inlineStyle["font-size"];
        }
        textElem->setFontSize(SvgPathParser::parseLength(fontSizeStr, 16.0));
        return textElem;
    }

    std::string SvgReader::collectTextContent(const SvgXmlNode& node)
    {
        std::string text = node.getTextContent();
        for (const std::shared_ptr<SvgXmlNode>& child : node.getChildren())
        {
            text += collectTextContent(*child);
        }
        return text;
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Geometry/VectorGraphics/Svg/SvgWriter.h"
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("SvgReader/RoundTripShapesGroupAndText")
{
    std::string svg = R"svg(<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 100 80">
  <defs><linearGradient id="ignored"/></defs>
  <g id="layer1" transform="translate(10, 5)">
    <rect id="box" x="0" y="0" width="20" height="10" fill="#ff0000"/>
    <path id="curve" d="M 0 0 L 10 0 Q 15 5 10 10 Z" fill="#00ff00" fill-rule="evenodd"/>
    <text id="label" x="5" y="15" font-family="sans-serif" font-size="12">Hammer</text>
  </g>
</svg>)svg";

    CADacomb::VectorGraphics::VectorGraphics doc = CADacomb::VectorGraphics::SvgReader::loadFromString(svg);
    REQUIRE(doc.hasViewBox());
    CHECK(doc.getViewBoxSize() == glm::dvec2(100.0, 80.0));
    REQUIRE(doc.getElements().size() == 1);
    CHECK(doc.getElements()[0]->getType() == CADacomb::VectorGraphics::VectorElementType::Group);

    auto group = std::dynamic_pointer_cast<CADacomb::VectorGraphics::VectorGroup>(doc.getElements()[0]);
    REQUIRE(group != nullptr);
    REQUIRE(group->getChildren().size() == 3);
    CHECK(group->getChildren()[0]->getType() == CADacomb::VectorGraphics::VectorElementType::Path);
    CHECK(group->getChildren()[1]->getType() == CADacomb::VectorGraphics::VectorElementType::Path);
    CHECK(group->getChildren()[2]->getType() == CADacomb::VectorGraphics::VectorElementType::Text);

    auto textElem = std::dynamic_pointer_cast<CADacomb::VectorGraphics::VectorText>(group->getChildren()[2]);
    REQUIRE(textElem != nullptr);
    CHECK(textElem->getText() == "Hammer");
    CHECK(textElem->getFontFamily() == "sans-serif");
    CHECK(textElem->getFontSize() == Catch::Approx(12.0));

    std::string                              saved    = CADacomb::VectorGraphics::SvgWriter::saveToString(doc);
    CADacomb::VectorGraphics::VectorGraphics reloaded = CADacomb::VectorGraphics::SvgReader::loadFromString(saved);
    REQUIRE(reloaded.getElements().size() == 1);
    auto reloadedGroup = std::dynamic_pointer_cast<CADacomb::VectorGraphics::VectorGroup>(reloaded.getElements()[0]);
    REQUIRE(reloadedGroup != nullptr);
    CHECK(reloadedGroup->getChildren().size() == 3);
}
#endif
