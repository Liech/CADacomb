#include "CADacomb/Geometry/VectorGraphics/Svg/SvgXmlParser.h"

#include <cctype>
#include "CADacomb/Geometry/VectorGraphics/Svg/SvgXmlNode.h"

namespace CADacomb::VectorGraphics
{
    SvgXmlParser::SvgXmlParser() {}

    SvgXmlParser::~SvgXmlParser() {}

    std::shared_ptr<SvgXmlNode> SvgXmlParser::parseRoot(const std::string& content)
    {
        size_t pos = 0;
        if (content.size() >= 3 && static_cast<unsigned char>(content[0]) == 0xEF && static_cast<unsigned char>(content[1]) == 0xBB && static_cast<unsigned char>(content[2]) == 0xBF)
        {
            pos = 3;
        }

        while (pos < content.size())
        {
            skipWhitespaceAndComments(content, pos);
            if (pos >= content.size())
            {
                break;
            }
            if (content[pos] == '<')
            {
                if (pos + 1 < content.size() && (content[pos + 1] == '?' || content[pos + 1] == '!'))
                {
                    skipWhitespaceAndComments(content, pos);
                    if (pos < content.size() && content[pos] == '<')
                    {
                        size_t closePos = content.find('>', pos);
                        if (closePos == std::string::npos)
                        {
                            break;
                        }
                        pos = closePos + 1;
                    }
                    continue;
                }
                return parseElement(content, pos);
            }
            pos++;
        }

        return nullptr;
    }

    std::shared_ptr<SvgXmlNode> SvgXmlParser::parseElement(const std::string& content, size_t& pos)
    {
        if (pos >= content.size() || content[pos] != '<')
        {
            return nullptr;
        }
        pos++;

        if (pos >= content.size() || content[pos] == '/' || content[pos] == '?' || content[pos] == '!')
        {
            return nullptr;
        }

        size_t nameStart = pos;
        while (pos < content.size() && !std::isspace(static_cast<unsigned char>(content[pos])) && content[pos] != '>' && content[pos] != '/')
        {
            pos++;
        }

        auto node = std::make_shared<SvgXmlNode>();
        node->setTagName(stripNamespacePrefix(content.substr(nameStart, pos - nameStart)));

        bool selfClosing = false;
        while (pos < content.size())
        {
            while (pos < content.size() && std::isspace(static_cast<unsigned char>(content[pos])))
            {
                pos++;
            }
            if (pos >= content.size())
            {
                break;
            }
            if (content[pos] == '>')
            {
                pos++;
                break;
            }
            if (content[pos] == '/' && pos + 1 < content.size() && content[pos + 1] == '>')
            {
                selfClosing = true;
                pos += 2;
                break;
            }

            size_t attrNameStart = pos;
            while (pos < content.size() && !std::isspace(static_cast<unsigned char>(content[pos])) && content[pos] != '=' && content[pos] != '>' && content[pos] != '/')
            {
                pos++;
            }
            std::string attrName = content.substr(attrNameStart, pos - attrNameStart);

            while (pos < content.size() && std::isspace(static_cast<unsigned char>(content[pos])))
            {
                pos++;
            }

            std::string attrValue;
            if (pos < content.size() && content[pos] == '=')
            {
                pos++;
                while (pos < content.size() && std::isspace(static_cast<unsigned char>(content[pos])))
                {
                    pos++;
                }
                if (pos < content.size() && (content[pos] == '"' || content[pos] == '\''))
                {
                    char   quote    = content[pos++];
                    size_t valStart = pos;
                    while (pos < content.size() && content[pos] != quote)
                    {
                        pos++;
                    }
                    attrValue = unescapeXml(content.substr(valStart, pos - valStart));
                    if (pos < content.size() && content[pos] == quote)
                    {
                        pos++;
                    }
                }
            }

            if (!attrName.empty())
            {
                node->setAttribute(attrName, attrValue);
            }
        }

        if (selfClosing)
        {
            return node;
        }

        while (pos < content.size())
        {
            if (content[pos] == '<')
            {
                if (pos + 1 < content.size() && content[pos + 1] == '/')
                {
                    size_t closePos = content.find('>', pos);
                    if (closePos == std::string::npos)
                    {
                        pos = content.size();
                    }
                    else
                    {
                        pos = closePos + 1;
                    }
                    break;
                }
                if (content.compare(pos, 4, "<!--") == 0)
                {
                    size_t endComment = content.find("-->", pos + 4);
                    pos               = (endComment == std::string::npos) ? content.size() : endComment + 3;
                    continue;
                }
                if (content.compare(pos, 9, "<![CDATA[") == 0)
                {
                    size_t endCdata = content.find("]]>", pos + 9);
                    if (endCdata == std::string::npos)
                    {
                        node->appendTextContent(content.substr(pos + 9));
                        pos = content.size();
                    }
                    else
                    {
                        node->appendTextContent(content.substr(pos + 9, endCdata - (pos + 9)));
                        pos = endCdata + 3;
                    }
                    continue;
                }
                if (pos + 1 < content.size() && (content[pos + 1] == '?' || content[pos + 1] == '!'))
                {
                    size_t closePos = content.find('>', pos);
                    pos             = (closePos == std::string::npos) ? content.size() : closePos + 1;
                    continue;
                }

                std::shared_ptr<SvgXmlNode> child = parseElement(content, pos);
                if (child)
                {
                    node->addChild(child);
                }
                else
                {
                    pos++;
                }
            }
            else
            {
                size_t textStart = pos;
                while (pos < content.size() && content[pos] != '<')
                {
                    pos++;
                }
                node->appendTextContent(unescapeXml(content.substr(textStart, pos - textStart)));
            }
        }

        return node;
    }

    void SvgXmlParser::skipWhitespaceAndComments(const std::string& content, size_t& pos)
    {
        while (pos < content.size())
        {
            while (pos < content.size() && std::isspace(static_cast<unsigned char>(content[pos])))
            {
                pos++;
            }
            if (content.compare(pos, 4, "<!--") == 0)
            {
                size_t endComment = content.find("-->", pos + 4);
                pos               = (endComment == std::string::npos) ? content.size() : endComment + 3;
                continue;
            }
            if (content.compare(pos, 2, "<?") == 0)
            {
                size_t endPi = content.find("?>", pos + 2);
                pos          = (endPi == std::string::npos) ? content.size() : endPi + 2;
                continue;
            }
            if (content.compare(pos, 2, "<!") == 0)
            {
                size_t endDecl = content.find('>', pos + 2);
                pos            = (endDecl == std::string::npos) ? content.size() : endDecl + 1;
                continue;
            }
            break;
        }
    }

    std::string SvgXmlParser::unescapeXml(const std::string& text)
    {
        std::string result;
        result.reserve(text.size());
        for (size_t i = 0; i < text.size(); i++)
        {
            if (text[i] == '&')
            {
                if (text.compare(i, 5, "&amp;") == 0)
                {
                    result += '&';
                    i += 4;
                }
                else if (text.compare(i, 4, "&lt;") == 0)
                {
                    result += '<';
                    i += 3;
                }
                else if (text.compare(i, 4, "&gt;") == 0)
                {
                    result += '>';
                    i += 3;
                }
                else if (text.compare(i, 6, "&quot;") == 0)
                {
                    result += '"';
                    i += 5;
                }
                else if (text.compare(i, 6, "&apos;") == 0)
                {
                    result += '\'';
                    i += 5;
                }
                else
                {
                    result += text[i];
                }
            }
            else
            {
                result += text[i];
            }
        }
        return result;
    }

    std::string SvgXmlParser::stripNamespacePrefix(const std::string& tagName)
    {
        size_t colonPos = tagName.find(':');
        if (colonPos != std::string::npos)
        {
            return tagName.substr(colonPos + 1);
        }
        return tagName;
    }
}
