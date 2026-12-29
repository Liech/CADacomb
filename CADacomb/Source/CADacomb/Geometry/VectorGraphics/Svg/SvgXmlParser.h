#pragma once

#include <memory>
#include <string>

namespace CADacomb::VectorGraphics
{
    class SvgXmlNode;
}

namespace CADacomb::VectorGraphics
{
    // Zero-dependency XML parser producing a tree of SvgXmlNode elements.
    class SvgXmlParser final
    {
      public:
        SvgXmlParser();
        virtual ~SvgXmlParser();

        static std::shared_ptr<SvgXmlNode> parseRoot(const std::string& content);

      private:
        static std::shared_ptr<SvgXmlNode> parseElement(const std::string& content, size_t& pos);
        static void                        skipWhitespaceAndComments(const std::string& content, size_t& pos);
        static std::string                 unescapeXml(const std::string& text);
        static std::string                 stripNamespacePrefix(const std::string& tagName);
    };
}
