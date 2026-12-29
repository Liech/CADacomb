#pragma once

#include <glm/glm.hpp>
#include <string>
#include <vector>

namespace CADacomb::VectorGraphics
{
    class VectorPath;
    class VectorSubpath;
}

namespace CADacomb::VectorGraphics
{
    // Parses SVG path data strings and numeric token lists into VectorPath geometry.
    class SvgPathParser final
    {
      public:
        SvgPathParser();
        virtual ~SvgPathParser();

        static void                parsePathData(const std::string& pathData, VectorPath& outPath);
        static void                addEllipseSubpath(VectorPath& outPath, double cx, double cy, double rx, double ry);
        static std::vector<double> parseNumberList(const std::string& text);
        static double              parseLength(const std::string& text, double defaultValue);

      private:
        static void addArcAsCubics(VectorSubpath& subpath, const glm::dvec2& startPoint, double rx, double ry, double xAxisRotationDeg, bool largeArcFlag, bool sweepFlag, const glm::dvec2& endPoint);
        static bool readNextNumber(const std::string& text, size_t& pos, double& outValue);
        static bool readNextFlag(const std::string& text, size_t& pos, bool& outFlag);
        static void skipSeparators(const std::string& text, size_t& pos);
    };
}
