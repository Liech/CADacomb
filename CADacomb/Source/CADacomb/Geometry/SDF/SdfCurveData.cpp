#include "CADacomb/Geometry/SDF/SdfCurveData.h"

#include <algorithm>
#include "CADacomb/Math/Formula/Formula.h"
#include <cassert>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>

namespace
{
    std::string replaceAllText(std::string text, const std::string& from, const std::string& to)
    {
        size_t pos = 0;
        while ((pos = text.find(from, pos)) != std::string::npos)
        {
            text.replace(pos, from.size(), to);
            pos += to.size();
        }
        return text;
    }

    double distancePointToCurve(const glm::dvec3& p, const CADacomb::SdfCurveEntry& curve)
    {
        double bestDistSq = std::numeric_limits<double>::max();
        for (size_t k = 0; k + 1 < curve.frames.size(); k++)
        {
            const glm::dvec3& a     = curve.frames[k].point;
            const glm::dvec3& b     = curve.frames[k + 1].point;
            glm::dvec3        ba    = b - a;
            double            baDot = glm::dot(ba, ba);
            double            h     = (baDot > 1e-12) ? std::clamp(glm::dot(p - a, ba) / baDot, 0.0, 1.0) : 0.0;
            glm::dvec3        diff  = p - (a + ba * h);
            double            dSq   = glm::dot(diff, diff);
            if (dSq < bestDistSq)
            {
                bestDistSq = dSq;
            }
        }
        return (bestDistSq < std::numeric_limits<double>::max()) ? std::sqrt(bestDistSq) : 1e9;
    }
}

namespace CADacomb
{
    SdfCurveData::SdfCurveData() {}

    SdfCurveData::~SdfCurveData() {}

    bool SdfCurveData::isEmpty() const
    {
        return curves.empty();
    }

    const std::vector<SdfCurveEntry>& SdfCurveData::getCurves() const
    {
        return curves;
    }

    void SdfCurveData::setCurves(const std::vector<SdfCurveEntry>& newCurves)
    {
        curves = newCurves;
    }

    double SdfCurveData::getTotalLength() const
    {
        return totalLength;
    }

    void SdfCurveData::setTotalLength(double newTotalLength)
    {
        totalLength = newTotalLength;
    }

    double SdfCurveData::getPadding() const
    {
        return padding;
    }

    void SdfCurveData::setPadding(double newPadding)
    {
        padding = newPadding;
    }

    double SdfCurveData::getSmoothBlend() const
    {
        return smoothBlend;
    }

    void SdfCurveData::setSmoothBlend(double newSmoothBlend)
    {
        smoothBlend = newSmoothBlend;
    }

    const std::string& SdfCurveData::getUserHelper() const
    {
        return userHelper;
    }

    void SdfCurveData::setUserHelper(const std::string& newUserHelper)
    {
        userHelper = newUserHelper;
    }

    const std::string& SdfCurveData::getUserExpression() const
    {
        return userExpression;
    }

    void SdfCurveData::setUserExpression(const std::string& newUserExpression)
    {
        userExpression = newUserExpression;
    }

    void SdfCurveData::recomputeEmptyDistances(SdfCurveGrid& grid)
    {
        const uint32_t nx    = grid.dim.x;
        const uint32_t ny    = grid.dim.y;
        const uint32_t nz    = grid.dim.z;
        const size_t   total = static_cast<size_t>(nx) * static_cast<size_t>(ny) * static_cast<size_t>(nz);
        if (total == 0 || grid.cells.size() != total)
        {
            return;
        }

        const float dx   = grid.cellSize.x;
        const float dy   = grid.cellSize.y;
        const float dz   = grid.cellSize.z;
        const float dxy  = std::sqrt(dx * dx + dy * dy);
        const float dxz  = std::sqrt(dx * dx + dz * dz);
        const float dyz  = std::sqrt(dy * dy + dz * dz);
        const float dxyz = std::sqrt(dx * dx + dy * dy + dz * dz);
        const float halfDiag = 0.5f * dxyz;
        const float infVal   = 1e6f;

        std::vector<float> dist(total, infVal);
        bool               anyNonEmpty = false;
        for (size_t i = 0; i < total; i++)
        {
            if (grid.cells[i].curveCount > 0u)
            {
                dist[i]     = 0.0f;
                anyNonEmpty = true;
            }
        }

        if (!anyNonEmpty)
        {
            for (size_t i = 0; i < total; i++)
            {
                grid.cells[i].emptyDist = 1e4f;
            }
            return;
        }

        auto idxOf = [nx, ny](uint32_t x, uint32_t y, uint32_t z) -> size_t
        {
            return static_cast<size_t>(x) + static_cast<size_t>(y) * nx + static_cast<size_t>(z) * nx * ny;
        };

        // Forward sweep (13 predecessors in 3x3x3 neighborhood).
        for (uint32_t z = 0; z < nz; z++)
        {
            for (uint32_t y = 0; y < ny; y++)
            {
                for (uint32_t x = 0; x < nx; x++)
                {
                    size_t cur = idxOf(x, y, z);
                    float  d   = dist[cur];
                    if (x > 0)
                    {
                        d = std::min(d, dist[idxOf(x - 1, y, z)] + dx);
                    }
                    if (y > 0)
                    {
                        d = std::min(d, dist[idxOf(x, y - 1, z)] + dy);
                        if (x > 0)
                        {
                            d = std::min(d, dist[idxOf(x - 1, y - 1, z)] + dxy);
                        }
                        if (x + 1 < nx)
                        {
                            d = std::min(d, dist[idxOf(x + 1, y - 1, z)] + dxy);
                        }
                    }
                    if (z > 0)
                    {
                        d = std::min(d, dist[idxOf(x, y, z - 1)] + dz);
                        if (x > 0)
                        {
                            d = std::min(d, dist[idxOf(x - 1, y, z - 1)] + dxz);
                        }
                        if (x + 1 < nx)
                        {
                            d = std::min(d, dist[idxOf(x + 1, y, z - 1)] + dxz);
                        }
                        if (y > 0)
                        {
                            d = std::min(d, dist[idxOf(x, y - 1, z - 1)] + dyz);
                            if (x > 0)
                            {
                                d = std::min(d, dist[idxOf(x - 1, y - 1, z - 1)] + dxyz);
                            }
                            if (x + 1 < nx)
                            {
                                d = std::min(d, dist[idxOf(x + 1, y - 1, z - 1)] + dxyz);
                            }
                        }
                        if (y + 1 < ny)
                        {
                            d = std::min(d, dist[idxOf(x, y + 1, z - 1)] + dyz);
                            if (x > 0)
                            {
                                d = std::min(d, dist[idxOf(x - 1, y + 1, z - 1)] + dxyz);
                            }
                            if (x + 1 < nx)
                            {
                                d = std::min(d, dist[idxOf(x + 1, y + 1, z - 1)] + dxyz);
                            }
                        }
                    }
                    dist[cur] = d;
                }
            }
        }

        // Backward sweep (13 successors in 3x3x3 neighborhood).
        for (uint32_t zi = nz; zi > 0; zi--)
        {
            uint32_t z = zi - 1u;
            for (uint32_t yi = ny; yi > 0; yi--)
            {
                uint32_t y = yi - 1u;
                for (uint32_t xi = nx; xi > 0; xi--)
                {
                    uint32_t x   = xi - 1u;
                    size_t   cur = idxOf(x, y, z);
                    float    d   = dist[cur];
                    if (x + 1 < nx)
                    {
                        d = std::min(d, dist[idxOf(x + 1, y, z)] + dx);
                    }
                    if (y + 1 < ny)
                    {
                        d = std::min(d, dist[idxOf(x, y + 1, z)] + dy);
                        if (x + 1 < nx)
                        {
                            d = std::min(d, dist[idxOf(x + 1, y + 1, z)] + dxy);
                        }
                        if (x > 0)
                        {
                            d = std::min(d, dist[idxOf(x - 1, y + 1, z)] + dxy);
                        }
                    }
                    if (z + 1 < nz)
                    {
                        d = std::min(d, dist[idxOf(x, y, z + 1)] + dz);
                        if (x + 1 < nx)
                        {
                            d = std::min(d, dist[idxOf(x + 1, y, z + 1)] + dxz);
                        }
                        if (x > 0)
                        {
                            d = std::min(d, dist[idxOf(x - 1, y, z + 1)] + dxz);
                        }
                        if (y + 1 < ny)
                        {
                            d = std::min(d, dist[idxOf(x, y + 1, z + 1)] + dyz);
                            if (x + 1 < nx)
                            {
                                d = std::min(d, dist[idxOf(x + 1, y + 1, z + 1)] + dxyz);
                            }
                            if (x > 0)
                            {
                                d = std::min(d, dist[idxOf(x - 1, y + 1, z + 1)] + dxyz);
                            }
                        }
                        if (y > 0)
                        {
                            d = std::min(d, dist[idxOf(x, y - 1, z + 1)] + dyz);
                            if (x + 1 < nx)
                            {
                                d = std::min(d, dist[idxOf(x + 1, y - 1, z + 1)] + dxyz);
                            }
                            if (x > 0)
                            {
                                d = std::min(d, dist[idxOf(x - 1, y - 1, z + 1)] + dxyz);
                            }
                        }
                    }
                    dist[cur] = d;
                }
            }
        }

        // Convert center-to-center distance to a conservative point-in-cell to boundary distance.
        // For empty cells directly bordering non-empty cells, keep the minimum step small so thin
        // features (e.g. ribs) near a cell boundary can never be skipped.
        const float minStep = std::min(std::min({ dx, dy, dz }) * 0.12f, 0.02f);
        for (size_t i = 0; i < total; i++)
        {
            if (grid.cells[i].curveCount > 0u)
            {
                grid.cells[i].emptyDist = 0.0f;
            }
            else
            {
                grid.cells[i].emptyDist = std::max(dist[i] - 2.0f * halfDiag, minStep);
            }
        }
    }

    SdfCurveGrid SdfCurveData::buildCullingGrid(uint32_t maxDim) const
    {
        SdfCurveGrid grid;
        if (curves.empty())
        {
            grid.dim   = glm::uvec3(1u, 1u, 1u);
            grid.cells = { SdfCurveGridCell() };
            return grid;
        }

        const double padBound = padding + smoothBlend;
        glm::dvec3   bMin(1e30);
        glm::dvec3   bMax(-1e30);
        for (const SdfCurveEntry& curve : curves)
        {
            for (const SdfCurveFrame& f : curve.frames)
            {
                bMin = glm::min(bMin, f.point);
                bMax = glm::max(bMax, f.point);
            }
        }
        bMin -= glm::dvec3(padBound + 0.02);
        bMax += glm::dvec3(padBound + 0.02);

        glm::dvec3 size    = glm::max(bMax - bMin, glm::dvec3(1e-3));
        double     maxAxis = std::max({ size.x, size.y, size.z });
        uint32_t   clamped = std::clamp(maxDim, 4u, 48u);

        grid.dim.x = std::clamp(static_cast<uint32_t>(std::ceil((size.x / maxAxis) * static_cast<double>(clamped))), 1u, clamped);
        grid.dim.y = std::clamp(static_cast<uint32_t>(std::ceil((size.y / maxAxis) * static_cast<double>(clamped))), 1u, clamped);
        grid.dim.z = std::clamp(static_cast<uint32_t>(std::ceil((size.z / maxAxis) * static_cast<double>(clamped))), 1u, clamped);

        grid.gridMin     = glm::vec3(bMin);
        grid.cellSize    = glm::vec3(size) / glm::vec3(grid.dim);
        grid.invCellSize = glm::vec3(1.0f) / glm::max(grid.cellSize, glm::vec3(1e-6f));

        const size_t totalCells = static_cast<size_t>(grid.dim.x) * static_cast<size_t>(grid.dim.y) * static_cast<size_t>(grid.dim.z);
        std::vector<std::vector<std::pair<double, uint32_t>>> buckets(totalCells);

        const double cellHalfDiag = 0.5 * glm::length(glm::dvec3(grid.cellSize));
        const double maxCurveDist = padBound + 1.5 * cellHalfDiag + 0.02;

        for (size_t c = 0; c < curves.size(); c++)
        {
            const SdfCurveEntry& curve = curves[c];
            if (curve.frames.size() < 2)
            {
                continue;
            }

            glm::dvec3 cMin = curve.frames.front().point;
            glm::dvec3 cMax = curve.frames.front().point;
            for (const SdfCurveFrame& f : curve.frames)
            {
                cMin = glm::min(cMin, f.point);
                cMax = glm::max(cMax, f.point);
            }
            cMin -= glm::dvec3(padBound + 0.02);
            cMax += glm::dvec3(padBound + 0.02);

            glm::ivec3 lo = glm::clamp(glm::ivec3(glm::floor((cMin - bMin) * glm::dvec3(grid.invCellSize))), glm::ivec3(0), glm::ivec3(grid.dim) - glm::ivec3(1));
            glm::ivec3 hi = glm::clamp(glm::ivec3(glm::floor((cMax - bMin) * glm::dvec3(grid.invCellSize))), glm::ivec3(0), glm::ivec3(grid.dim) - glm::ivec3(1));

            for (int z = lo.z; z <= hi.z; z++)
            {
                for (int y = lo.y; y <= hi.y; y++)
                {
                    for (int x = lo.x; x <= hi.x; x++)
                    {
                        glm::dvec3 cellCenter = bMin + (glm::dvec3(static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5, static_cast<double>(z) + 0.5)) * glm::dvec3(grid.cellSize);
                        double     dist       = distancePointToCurve(cellCenter, curve);
                        if (dist <= maxCurveDist)
                        {
                            size_t cellIdx = static_cast<size_t>(x) + static_cast<size_t>(y) * grid.dim.x + static_cast<size_t>(z) * grid.dim.x * grid.dim.y;
                            buckets[cellIdx].emplace_back(dist, static_cast<uint32_t>(c));
                        }
                    }
                }
            }
        }

        grid.cells.resize(totalCells);
        grid.curveIndices.clear();
        for (size_t i = 0; i < totalCells; i++)
        {
            auto& bucket = buckets[i];
            std::sort(bucket.begin(), bucket.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

            grid.cells[i].listOffset = static_cast<uint32_t>(grid.curveIndices.size());
            grid.cells[i].curveCount = static_cast<uint32_t>(bucket.size());
            grid.cells[i].emptyDist  = 0.0f;
            for (const auto& entry : bucket)
            {
                grid.curveIndices.push_back(entry.second);
            }
        }

        recomputeEmptyDistances(grid);
        return grid;
    }

    Formula SdfCurveData::emitStandaloneFormula(const std::string& formulaName, const std::string& suffix) const
    {
        std::string bodyFn   = "_csdfBody_" + suffix;
        std::string smoothFn = "_csdfSmoothMin_" + suffix;
        std::string expr     = userExpression;
        expr                 = replaceAllText(expr, "input[0]", "_p.x");
        expr                 = replaceAllText(expr, "input[1]", "_p.y");
        expr                 = replaceAllText(expr, "input[2]", "_p.z");
        expr                 = replaceAllText(expr, "output[0]", "_curveOut");

        std::ostringstream helperOut;
        helperOut << std::fixed << std::setprecision(7);
        if (!userHelper.empty())
        {
            helperOut << userHelper << "\n\n";
        }

        bool useSmoothMin = (smoothBlend > 0.0 && curves.size() > 1);
        if (useSmoothMin)
        {
            helperOut << "float " << smoothFn << "(float a, float b, float k)\n{\n";
            helperOut << "    float h = max(k - abs(a - b), 0.0) / k;\n";
            helperOut << "    return min(a, b) - h * h * k * 0.25;\n";
            helperOut << "}\n\n";
        }

        helperOut << "float " << bodyFn
                  << "(float3 _p, float curveProgress, float curveDistanceAlong, float curveLength, float curveOffsetRight, float curveOffsetUp, float curveDistance, float globalProgress, float "
                     "curveIndex, float curveCount)\n{\n";
        helperOut << "    float _curveOut = 0.0;\n";
        {
            std::istringstream exprStream(expr);
            std::string        line;
            while (std::getline(exprStream, line))
            {
                helperOut << "    " << line << "\n";
            }
        }
        helperOut << "    return _curveOut;\n";
        helperOut << "}\n";

        std::ostringstream exprOut;
        exprOut << std::fixed << std::setprecision(7);
        exprOut << "float3 _p = float3(input[0], input[1], input[2]);\n";

        if (curves.empty())
        {
            exprOut << "output[0] = " << bodyFn << "(_p, 0.0, 0.0, 0.0, _p.x, _p.y, length(_p), 0.0, 0.0, 0.0);\n";
        }
        else
        {
            double invTotalLen = 1.0 / std::max(totalLength, 1e-6);
            double curveCountF = static_cast<double>(curves.size());
            double padBound    = padding + smoothBlend;

            exprOut << "float _result = 1e9;\n";
            exprOut << "float _hasResult = 0.0;\n";
            exprOut << "float3 _boxQ = float3(0.0, 0.0, 0.0);\n";
            exprOut << "float _boxDist = 0.0;\n";
            exprOut << "float _bestDistSq = 1e20;\n";
            exprOut << "float _bestDist = 0.0;\n";
            exprOut << "float _capsuleDist = 0.0;\n";
            exprOut << "float3 _bestPt = float3(0.0, 0.0, 0.0);\n";
            exprOut << "float _bestS = 0.0;\n";
            exprOut << "float3 _bestRight = float3(1.0, 0.0, 0.0);\n";
            exprOut << "float3 _bestUp = float3(0.0, 1.0, 0.0);\n";
            exprOut << "float _h = 0.0;\n";
            exprOut << "float3 _segPt = float3(0.0, 0.0, 0.0);\n";
            exprOut << "float3 _segDiff = float3(0.0, 0.0, 0.0);\n";
            exprOut << "float _segDistSq = 0.0;\n";
            exprOut << "float3 _rel = float3(0.0, 0.0, 0.0);\n";
            exprOut << "float3 _rAxis = float3(1.0, 0.0, 0.0);\n";
            exprOut << "float3 _uAxis = float3(0.0, 1.0, 0.0);\n";
            exprOut << "float _cVal = 0.0;\n";

            for (size_t c = 0; c < curves.size(); c++)
            {
                const SdfCurveEntry& sc      = curves[c];
                double               invLenC = 1.0 / std::max(sc.length, 1e-6);

                glm::dvec3 cMin = sc.frames.front().point;
                glm::dvec3 cMax = sc.frames.front().point;
                for (const SdfCurveFrame& frame : sc.frames)
                {
                    cMin = glm::min(cMin, frame.point);
                    cMax = glm::max(cMax, frame.point);
                }
                cMin -= glm::dvec3(padBound);
                cMax += glm::dvec3(padBound);

                exprOut << "_boxQ = max(float3(" << cMin.x << ", " << cMin.y << ", " << cMin.z << ") - _p, max(_p - float3(" << cMax.x << ", " << cMax.y << ", " << cMax.z
                        << "), float3(0.0, 0.0, 0.0)));\n";
                exprOut << "_boxDist = length(_boxQ);\n";
                if (useSmoothMin)
                {
                    exprOut << "if (_boxDist <= 0.02)\n{\n";
                }
                else
                {
                    exprOut << "if (_boxDist <= 0.02 && (_boxDist <= 0.0 || _boxDist < _result))\n{\n";
                }
                exprOut << "    _bestDistSq = 1e20;\n";
                for (size_t k = 0; k + 1 < sc.frames.size(); k++)
                {
                    const SdfCurveFrame& fa    = sc.frames[k];
                    const SdfCurveFrame& fb    = sc.frames[k + 1];
                    glm::dvec3           ba    = fb.point - fa.point;
                    double               baDot = glm::dot(ba, ba);
                    if (baDot <= 1e-12)
                    {
                        continue;
                    }
                    double     invBaDot = 1.0 / baDot;
                    double     ds       = fb.arcLength - fa.arcLength;
                    glm::dvec3 dr       = fb.right - fa.right;
                    glm::dvec3 du       = fb.up - fa.up;

                    exprOut << "    _h = clamp(dot(_p - float3(" << fa.point.x << ", " << fa.point.y << ", " << fa.point.z << "), float3(" << ba.x << ", " << ba.y << ", " << ba.z << ")) * "
                            << invBaDot << ", 0.0, 1.0);\n";
                    exprOut << "    _segPt = float3(" << fa.point.x << ", " << fa.point.y << ", " << fa.point.z << ") + float3(" << ba.x << ", " << ba.y << ", " << ba.z << ") * _h;\n";
                    exprOut << "    _segDiff = _p - _segPt;\n";
                    exprOut << "    _segDistSq = dot(_segDiff, _segDiff);\n";
                    exprOut << "    if (_segDistSq < _bestDistSq)\n    {\n";
                    exprOut << "        _bestDistSq = _segDistSq;\n";
                    exprOut << "        _bestPt = _segPt;\n";
                    exprOut << "        _bestS = " << fa.arcLength << " + " << ds << " * _h;\n";
                    exprOut << "        _bestRight = float3(" << fa.right.x << ", " << fa.right.y << ", " << fa.right.z << ") + float3(" << dr.x << ", " << dr.y << ", " << dr.z << ") * _h;\n";
                    exprOut << "        _bestUp = float3(" << fa.up.x << ", " << fa.up.y << ", " << fa.up.z << ") + float3(" << du.x << ", " << du.y << ", " << du.z << ") * _h;\n";
                    exprOut << "    }\n";
                }

                exprOut << "    _bestDist = sqrt(_bestDistSq);\n";
                exprOut << "    _capsuleDist = _bestDist - " << padBound << ";\n";
                if (useSmoothMin)
                {
                    exprOut << "    if (_capsuleDist <= 0.02)\n    {\n";
                }
                else
                {
                    exprOut << "    if (_capsuleDist <= 0.02 && (_capsuleDist <= 0.0 || _capsuleDist < _result))\n    {\n";
                }
                exprOut << "        _rel = _p - _bestPt;\n";
                exprOut << "        _rAxis = _bestRight / max(length(_bestRight), 0.000001);\n";
                exprOut << "        _uAxis = _bestUp / max(length(_bestUp), 0.000001);\n";
                exprOut << "        _cVal = " << bodyFn << "(_p, _bestS * " << invLenC << ", _bestS, " << sc.length << ", dot(_rel, _rAxis), dot(_rel, _uAxis), _bestDist, (" << sc.globalStart
                        << " + _bestS) * " << invTotalLen << ", " << static_cast<double>(c) << ", " << curveCountF << ");\n";

                if (useSmoothMin)
                {
                    exprOut << "        if (_hasResult > 0.5)\n        {\n";
                    exprOut << "            _result = " << smoothFn << "(_result, _cVal, " << smoothBlend << ");\n";
                    exprOut << "        }\n";
                    exprOut << "        if (_hasResult <= 0.5)\n        {\n";
                    exprOut << "            _result = min(_result, _cVal);\n";
                    exprOut << "            _hasResult = 1.0;\n";
                    exprOut << "        }\n";
                }
                else
                {
                    exprOut << "        _result = min(_result, _cVal);\n";
                    exprOut << "        _hasResult = 1.0;\n";
                }

                exprOut << "    }\n";
                exprOut << "    if (_capsuleDist > 0.02)\n    {\n";
                exprOut << "        if (_capsuleDist < _result)\n        {\n";
                exprOut << "            _result = _capsuleDist;\n";
                exprOut << "        }\n";
                exprOut << "    }\n";
                exprOut << "}\n";
                exprOut << "if (_boxDist > 0.02)\n{\n";
                exprOut << "    if (_boxDist < _result)\n    {\n";
                exprOut << "        _result = _boxDist;\n";
                exprOut << "    }\n";
                exprOut << "}\n";
            }

            exprOut << "output[0] = _result;\n";
        }

        Formula generated;
        generated.setName(formulaName);
        generated.setInputCount(3);
        generated.setOutputCount(1);
        generated.setHelper(helperOut.str());
        generated.setExpression(exprOut.str());
        return generated;
    }

    nlohmann::json SdfCurveData::toJson() const
    {
        nlohmann::json json;
        json["Version"]        = 1;
        json["TotalLength"]    = totalLength;
        json["Padding"]        = padding;
        json["SmoothBlend"]    = smoothBlend;
        json["UserHelper"]     = userHelper;
        json["UserExpression"] = userExpression;

        nlohmann::json curvesJson = nlohmann::json::array();
        for (const SdfCurveEntry& curve : curves)
        {
            nlohmann::json framesJson = nlohmann::json::array();
            for (const SdfCurveFrame& f : curve.frames)
            {
                framesJson.push_back({
                  {     "p", { f.point.x, f.point.y, f.point.z } },
                  {     "r", { f.right.x, f.right.y, f.right.z } },
                  {     "u",       { f.up.x, f.up.y, f.up.z } },
                  { "arc",                           f.arcLength }
                });
            }
            curvesJson.push_back({
              {      "length",       curve.length },
              { "globalStart",  curve.globalStart },
              {      "frames",         framesJson }
            });
        }
        json["Curves"] = curvesJson;
        return json;
    }

    SdfCurveData SdfCurveData::fromJson(const nlohmann::json& json)
    {
        assert(json.at("Version").get<int>() == 1);

        SdfCurveData data;
        data.totalLength    = json.at("TotalLength").get<double>();
        data.padding        = json.at("Padding").get<double>();
        data.smoothBlend    = json.at("SmoothBlend").get<double>();
        data.userHelper     = json.at("UserHelper").get<std::string>();
        data.userExpression = json.at("UserExpression").get<std::string>();

        const nlohmann::json& curvesJson = json.at("Curves");
        data.curves.reserve(curvesJson.size());
        for (const nlohmann::json& cJson : curvesJson)
        {
            SdfCurveEntry entry;
            entry.length      = cJson.at("length").get<double>();
            entry.globalStart = cJson.at("globalStart").get<double>();
            const nlohmann::json& framesJson = cJson.at("frames");
            entry.frames.reserve(framesJson.size());
            for (const nlohmann::json& fJson : framesJson)
            {
                SdfCurveFrame frame;
                const auto&   p = fJson.at("p");
                const auto&   r = fJson.at("r");
                const auto&   u = fJson.at("u");
                frame.point     = glm::dvec3(p.at(0).get<double>(), p.at(1).get<double>(), p.at(2).get<double>());
                frame.right     = glm::dvec3(r.at(0).get<double>(), r.at(1).get<double>(), r.at(2).get<double>());
                frame.up        = glm::dvec3(u.at(0).get<double>(), u.at(1).get<double>(), u.at(2).get<double>());
                frame.arcLength = fJson.at("arc").get<double>();
                entry.frames.push_back(frame);
            }
            data.curves.push_back(std::move(entry));
        }

        return data;
    }
}
