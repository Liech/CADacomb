#include "CADacomb/Geometry/VectorGraphics/Svg/SvgPathParser.h"

#include <algorithm>
#include "CADacomb/Geometry/VectorGraphics/Data/Path/VectorPath.h"
#include <cctype>
#include <cmath>
#include <exception>

namespace CADacomb::VectorGraphics
{
    SvgPathParser::SvgPathParser() {}

    SvgPathParser::~SvgPathParser() {}

    void SvgPathParser::parsePathData(const std::string& pathData, VectorPath& outPath)
    {
        size_t        pos     = 0;
        char          command = 0;
        glm::dvec2    current(0.0, 0.0);
        glm::dvec2    subpathStart(0.0, 0.0);
        glm::dvec2    lastControl(0.0, 0.0);
        char          lastCommand = 0;
        bool          hasSubpath  = false;
        VectorSubpath activeSubpath;

        while (pos < pathData.size())
        {
            skipSeparators(pathData, pos);
            if (pos >= pathData.size())
            {
                break;
            }

            if (std::isalpha(static_cast<unsigned char>(pathData[pos])))
            {
                command = pathData[pos++];
            }
            else if (command == 0)
            {
                pos++;
                continue;
            }

            bool relative = std::islower(static_cast<unsigned char>(command)) != 0;
            char upper    = static_cast<char>(std::toupper(static_cast<unsigned char>(command)));

            if (upper == 'Z')
            {
                if (hasSubpath)
                {
                    activeSubpath.close();
                    outPath.addSubpath(activeSubpath);
                    hasSubpath = false;
                }
                current     = subpathStart;
                lastCommand = upper;
                command     = 0;
                continue;
            }

            if (upper == 'M')
            {
                double x = 0.0;
                double y = 0.0;
                if (!readNextNumber(pathData, pos, x) || !readNextNumber(pathData, pos, y))
                {
                    break;
                }
                if (hasSubpath && !activeSubpath.isEmpty())
                {
                    outPath.addSubpath(activeSubpath);
                }

                glm::dvec2 target = relative ? (current + glm::dvec2(x, y)) : glm::dvec2(x, y);
                activeSubpath     = VectorSubpath(target);
                hasSubpath        = true;
                current           = target;
                subpathStart      = target;
                lastCommand       = upper;
                command           = relative ? 'l' : 'L';
            }
            else if (upper == 'L')
            {
                double x = 0.0;
                double y = 0.0;
                if (!readNextNumber(pathData, pos, x) || !readNextNumber(pathData, pos, y))
                {
                    break;
                }
                if (!hasSubpath)
                {
                    activeSubpath = VectorSubpath(current);
                    hasSubpath    = true;
                    subpathStart  = current;
                }
                glm::dvec2 target = relative ? (current + glm::dvec2(x, y)) : glm::dvec2(x, y);
                activeSubpath.lineTo(target);
                current     = target;
                lastCommand = upper;
            }
            else if (upper == 'H')
            {
                double x = 0.0;
                if (!readNextNumber(pathData, pos, x))
                {
                    break;
                }
                if (!hasSubpath)
                {
                    activeSubpath = VectorSubpath(current);
                    hasSubpath    = true;
                    subpathStart  = current;
                }
                glm::dvec2 target(relative ? (current.x + x) : x, current.y);
                activeSubpath.lineTo(target);
                current     = target;
                lastCommand = upper;
            }
            else if (upper == 'V')
            {
                double y = 0.0;
                if (!readNextNumber(pathData, pos, y))
                {
                    break;
                }
                if (!hasSubpath)
                {
                    activeSubpath = VectorSubpath(current);
                    hasSubpath    = true;
                    subpathStart  = current;
                }
                glm::dvec2 target(current.x, relative ? (current.y + y) : y);
                activeSubpath.lineTo(target);
                current     = target;
                lastCommand = upper;
            }
            else if (upper == 'C')
            {
                double x1 = 0.0;
                double y1 = 0.0;
                double x2 = 0.0;
                double y2 = 0.0;
                double x  = 0.0;
                double y  = 0.0;
                if (!readNextNumber(pathData, pos, x1) || !readNextNumber(pathData, pos, y1) || !readNextNumber(pathData, pos, x2) || !readNextNumber(pathData, pos, y2) ||
                    !readNextNumber(pathData, pos, x) || !readNextNumber(pathData, pos, y))
                {
                    break;
                }
                if (!hasSubpath)
                {
                    activeSubpath = VectorSubpath(current);
                    hasSubpath    = true;
                    subpathStart  = current;
                }
                glm::dvec2 cp1 = relative ? (current + glm::dvec2(x1, y1)) : glm::dvec2(x1, y1);
                glm::dvec2 cp2 = relative ? (current + glm::dvec2(x2, y2)) : glm::dvec2(x2, y2);
                glm::dvec2 end = relative ? (current + glm::dvec2(x, y)) : glm::dvec2(x, y);
                activeSubpath.cubicTo(cp1, cp2, end);
                lastControl = cp2;
                current     = end;
                lastCommand = upper;
            }
            else if (upper == 'S')
            {
                double x2 = 0.0;
                double y2 = 0.0;
                double x  = 0.0;
                double y  = 0.0;
                if (!readNextNumber(pathData, pos, x2) || !readNextNumber(pathData, pos, y2) || !readNextNumber(pathData, pos, x) || !readNextNumber(pathData, pos, y))
                {
                    break;
                }
                if (!hasSubpath)
                {
                    activeSubpath = VectorSubpath(current);
                    hasSubpath    = true;
                    subpathStart  = current;
                }
                glm::dvec2 cp1 = (lastCommand == 'C' || lastCommand == 'S') ? (2.0 * current - lastControl) : current;
                glm::dvec2 cp2 = relative ? (current + glm::dvec2(x2, y2)) : glm::dvec2(x2, y2);
                glm::dvec2 end = relative ? (current + glm::dvec2(x, y)) : glm::dvec2(x, y);
                activeSubpath.cubicTo(cp1, cp2, end);
                lastControl = cp2;
                current     = end;
                lastCommand = upper;
            }
            else if (upper == 'Q')
            {
                double x1 = 0.0;
                double y1 = 0.0;
                double x  = 0.0;
                double y  = 0.0;
                if (!readNextNumber(pathData, pos, x1) || !readNextNumber(pathData, pos, y1) || !readNextNumber(pathData, pos, x) || !readNextNumber(pathData, pos, y))
                {
                    break;
                }
                if (!hasSubpath)
                {
                    activeSubpath = VectorSubpath(current);
                    hasSubpath    = true;
                    subpathStart  = current;
                }
                glm::dvec2 cp  = relative ? (current + glm::dvec2(x1, y1)) : glm::dvec2(x1, y1);
                glm::dvec2 end = relative ? (current + glm::dvec2(x, y)) : glm::dvec2(x, y);
                activeSubpath.quadraticTo(cp, end);
                lastControl = cp;
                current     = end;
                lastCommand = upper;
            }
            else if (upper == 'T')
            {
                double x = 0.0;
                double y = 0.0;
                if (!readNextNumber(pathData, pos, x) || !readNextNumber(pathData, pos, y))
                {
                    break;
                }
                if (!hasSubpath)
                {
                    activeSubpath = VectorSubpath(current);
                    hasSubpath    = true;
                    subpathStart  = current;
                }
                glm::dvec2 cp  = (lastCommand == 'Q' || lastCommand == 'T') ? (2.0 * current - lastControl) : current;
                glm::dvec2 end = relative ? (current + glm::dvec2(x, y)) : glm::dvec2(x, y);
                activeSubpath.quadraticTo(cp, end);
                lastControl = cp;
                current     = end;
                lastCommand = upper;
            }
            else if (upper == 'A')
            {
                double rx       = 0.0;
                double ry       = 0.0;
                double rotation = 0.0;
                bool   largeArc = false;
                bool   sweep    = false;
                double x        = 0.0;
                double y        = 0.0;
                if (!readNextNumber(pathData, pos, rx) || !readNextNumber(pathData, pos, ry) || !readNextNumber(pathData, pos, rotation) || !readNextFlag(pathData, pos, largeArc) ||
                    !readNextFlag(pathData, pos, sweep) || !readNextNumber(pathData, pos, x) || !readNextNumber(pathData, pos, y))
                {
                    break;
                }
                if (!hasSubpath)
                {
                    activeSubpath = VectorSubpath(current);
                    hasSubpath    = true;
                    subpathStart  = current;
                }
                glm::dvec2 end = relative ? (current + glm::dvec2(x, y)) : glm::dvec2(x, y);
                addArcAsCubics(activeSubpath, current, rx, ry, rotation, largeArc, sweep, end);
                current     = end;
                lastCommand = upper;
            }
            else
            {
                command = 0;
            }
        }

        if (hasSubpath && !activeSubpath.isEmpty())
        {
            outPath.addSubpath(activeSubpath);
        }
    }

    void SvgPathParser::addEllipseSubpath(VectorPath& outPath, double cx, double cy, double rx, double ry)
    {
        constexpr double kappa = 0.5522847498307936;
        double           kx    = rx * kappa;
        double           ky    = ry * kappa;

        VectorSubpath subpath(glm::dvec2(cx + rx, cy));
        subpath.cubicTo(glm::dvec2(cx + rx, cy + ky), glm::dvec2(cx + kx, cy + ry), glm::dvec2(cx, cy + ry));
        subpath.cubicTo(glm::dvec2(cx - kx, cy + ry), glm::dvec2(cx - rx, cy + ky), glm::dvec2(cx - rx, cy));
        subpath.cubicTo(glm::dvec2(cx - rx, cy - ky), glm::dvec2(cx - kx, cy - ry), glm::dvec2(cx, cy - ry));
        subpath.cubicTo(glm::dvec2(cx + kx, cy - ry), glm::dvec2(cx + rx, cy - ky), glm::dvec2(cx + rx, cy));
        subpath.close();
        outPath.addSubpath(subpath);
    }

    std::vector<double> SvgPathParser::parseNumberList(const std::string& text)
    {
        std::vector<double> values;
        size_t              pos   = 0;
        double              value = 0.0;
        while (readNextNumber(text, pos, value))
        {
            values.push_back(value);
        }
        return values;
    }

    double SvgPathParser::parseLength(const std::string& text, double defaultValue)
    {
        size_t pos   = 0;
        double value = defaultValue;
        if (!readNextNumber(text, pos, value))
        {
            return defaultValue;
        }
        return value;
    }

    void SvgPathParser::addArcAsCubics(VectorSubpath&    subpath,
                                       const glm::dvec2& startPoint,
                                       double            rxInput,
                                       double            ryInput,
                                       double            xAxisRotationDeg,
                                       bool              largeArcFlag,
                                       bool              sweepFlag,
                                       const glm::dvec2& endPoint)
    {
        double rx = std::abs(rxInput);
        double ry = std::abs(ryInput);
        if (rx < 1e-9 || ry < 1e-9 || glm::length(endPoint - startPoint) < 1e-9)
        {
            subpath.lineTo(endPoint);
            return;
        }

        constexpr double pi     = 3.14159265358979323846;
        double           phi    = xAxisRotationDeg * (pi / 180.0);
        double           cosPhi = std::cos(phi);
        double           sinPhi = std::sin(phi);

        glm::dvec2 halfDelta = (startPoint - endPoint) * 0.5;
        double     x1p       = cosPhi * halfDelta.x + sinPhi * halfDelta.y;
        double     y1p       = -sinPhi * halfDelta.x + cosPhi * halfDelta.y;

        double lambda = (x1p * x1p) / (rx * rx) + (y1p * y1p) / (ry * ry);
        if (lambda > 1.0)
        {
            double scale = std::sqrt(lambda);
            rx *= scale;
            ry *= scale;
        }

        double rx2   = rx * rx;
        double ry2   = ry * ry;
        double x1p2  = x1p * x1p;
        double y1p2  = y1p * y1p;
        double denom = rx2 * y1p2 + ry2 * x1p2;
        double num   = std::max(0.0, rx2 * ry2 - denom);
        double coeff = (denom > 1e-12) ? std::sqrt(num / denom) : 0.0;
        if (largeArcFlag == sweepFlag)
        {
            coeff = -coeff;
        }

        double cxp = coeff * (rx * y1p / ry);
        double cyp = coeff * (-ry * x1p / rx);

        glm::dvec2 mid = (startPoint + endPoint) * 0.5;
        glm::dvec2 center(cosPhi * cxp - sinPhi * cyp + mid.x, sinPhi * cxp + cosPhi * cyp + mid.y);

        glm::dvec2 u((x1p - cxp) / rx, (y1p - cyp) / ry);
        glm::dvec2 v((-x1p - cxp) / rx, (-y1p - cyp) / ry);

        double startAngle = std::atan2(u.y, u.x);
        double deltaAngle = std::atan2(u.x * v.y - u.y * v.x, u.x * v.x + u.y * v.y);
        if (!sweepFlag && deltaAngle > 0.0)
        {
            deltaAngle -= 2.0 * pi;
        }
        else if (sweepFlag && deltaAngle < 0.0)
        {
            deltaAngle += 2.0 * pi;
        }

        int    segments = std::max(1, static_cast<int>(std::ceil(std::abs(deltaAngle) / (pi * 0.5))));
        double step     = deltaAngle / static_cast<double>(segments);
        double alpha    = (4.0 / 3.0) * std::tan(step * 0.25);

        for (int i = 0; i < segments; i++)
        {
            double t1 = startAngle + static_cast<double>(i) * step;
            double t2 = t1 + step;

            glm::dvec2 p1(std::cos(t1), std::sin(t1));
            glm::dvec2 p2(std::cos(t2), std::sin(t2));
            glm::dvec2 q1 = p1 + alpha * glm::dvec2(-p1.y, p1.x);
            glm::dvec2 q2 = p2 - alpha * glm::dvec2(-p2.y, p2.x);

            glm::dvec2 cp1(cosPhi * (rx * q1.x) - sinPhi * (ry * q1.y) + center.x, sinPhi * (rx * q1.x) + cosPhi * (ry * q1.y) + center.y);
            glm::dvec2 cp2(cosPhi * (rx * q2.x) - sinPhi * (ry * q2.y) + center.x, sinPhi * (rx * q2.x) + cosPhi * (ry * q2.y) + center.y);
            glm::dvec2 ep(cosPhi * (rx * p2.x) - sinPhi * (ry * p2.y) + center.x, sinPhi * (rx * p2.x) + cosPhi * (ry * p2.y) + center.y);
            if (i + 1 == segments)
            {
                ep = endPoint;
            }
            subpath.cubicTo(cp1, cp2, ep);
        }
    }

    bool SvgPathParser::readNextNumber(const std::string& text, size_t& pos, double& outValue)
    {
        skipSeparators(text, pos);
        if (pos >= text.size())
        {
            return false;
        }

        size_t start = pos;
        if (text[pos] == '+' || text[pos] == '-')
        {
            pos++;
        }

        bool hasDigits = false;
        while (pos < text.size() && std::isdigit(static_cast<unsigned char>(text[pos])))
        {
            hasDigits = true;
            pos++;
        }

        if (pos < text.size() && text[pos] == '.')
        {
            pos++;
            while (pos < text.size() && std::isdigit(static_cast<unsigned char>(text[pos])))
            {
                hasDigits = true;
                pos++;
            }
        }

        if (!hasDigits)
        {
            pos = start;
            return false;
        }

        if (pos < text.size() && (text[pos] == 'e' || text[pos] == 'E'))
        {
            size_t expPos = pos + 1;
            if (expPos < text.size() && (text[expPos] == '+' || text[expPos] == '-'))
            {
                expPos++;
            }
            if (expPos < text.size() && std::isdigit(static_cast<unsigned char>(text[expPos])))
            {
                pos = expPos;
                while (pos < text.size() && std::isdigit(static_cast<unsigned char>(text[pos])))
                {
                    pos++;
                }
            }
        }

        try
        {
            outValue = std::stod(text.substr(start, pos - start));
            return true;
        }
        catch (const std::exception&)
        {
            return false;
        }
    }

    bool SvgPathParser::readNextFlag(const std::string& text, size_t& pos, bool& outFlag)
    {
        skipSeparators(text, pos);
        if (pos >= text.size())
        {
            return false;
        }
        if (text[pos] == '0')
        {
            outFlag = false;
            pos++;
            return true;
        }
        if (text[pos] == '1')
        {
            outFlag = true;
            pos++;
            return true;
        }
        return false;
    }

    void SvgPathParser::skipSeparators(const std::string& text, size_t& pos)
    {
        while (pos < text.size() && (std::isspace(static_cast<unsigned char>(text[pos])) || text[pos] == ','))
        {
            pos++;
        }
    }
}
