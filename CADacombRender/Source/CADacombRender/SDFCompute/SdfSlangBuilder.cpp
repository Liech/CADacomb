#include "CADacombRender/SDFCompute/SdfSlangBuilder.h"

#include "CADacomb/Geometry/SDF/Sdf.h"
#include "CADacomb/Math/Interpolation/CurveInterpolator.h"
#include "CADacombRender/FormulaSlangEmitter.h"

#include <algorithm>
#include <utility>

namespace
{
    std::string replaceAllSlang(std::string text, const std::string& from, const std::string& to)
    {
        size_t pos = 0;
        while ((pos = text.find(from, pos)) != std::string::npos)
        {
            text.replace(pos, from.size(), to);
            pos += to.size();
        }
        return text;
    }
}

namespace CADacomb::Render
{
    std::mutex SdfSlangBuilder::computeMutex;

    SdfSlangBuilder::SdfSlangBuilder() {}

    SdfSlangBuilder::~SdfSlangBuilder() {}

    std::mutex& SdfSlangBuilder::getComputeMutex()
    {
        return computeMutex;
    }

    void SdfSlangBuilder::emitCurveNodeCode(std::ostringstream& out, const CADacomb::Sdf& nodeSdf, size_t curveSetIdx, const std::string& indent)
    {
        const CADacomb::SdfCurveData& cd = nodeSdf.getCurveData();
        if (!cd.getUserHelper().empty())
        {
            std::istringstream hStream(cd.getUserHelper());
            std::string        line;
            while (std::getline(hStream, line))
            {
                out << indent << line << "\n";
            }
            out << "\n";
        }

        out << indent << "float _csdfSmoothMin(float a, float b, float k)\n";
        out << indent << "{\n";
        out << indent << "    float h = max(k - abs(a - b), 0.0) / k;\n";
        out << indent << "    return min(a, b) - h * h * k * 0.25;\n";
        out << indent << "}\n\n";

        std::string userExpr = cd.getUserExpression();
        userExpr             = replaceAllSlang(userExpr, "input[0]", "_p.x");
        userExpr             = replaceAllSlang(userExpr, "input[1]", "_p.y");
        userExpr             = replaceAllSlang(userExpr, "input[2]", "_p.z");
        userExpr             = replaceAllSlang(userExpr, "output[0]", "_curveOut");

        out << indent
            << "float _csdfBody(float3 _p, float curveProgress, float curveDistanceAlong, float curveLength, float curveOffsetRight, float curveOffsetUp, float curveDistance, float globalProgress, "
               "float curveIndex, float curveCount)\n";
        out << indent << "{\n";
        out << indent << "    float _curveOut = 0.0;\n";
        {
            std::istringstream eStream(userExpr);
            std::string        line;
            while (std::getline(eStream, line))
            {
                out << indent << "    " << line << "\n";
            }
        }
        out << indent << "    return _curveOut;\n";
        out << indent << "}\n\n";

        out << indent << "float _evalSingleCurve(uint cIdx, float3 _p)\n";
        out << indent << "{\n";
        out << indent << "    SdfGpuCurveHeader ch = sdfCurveHeaders[cIdx];\n";
        out << indent << "    float  bestDistSq = 1e20;\n";
        out << indent << "    float3 bestPt     = float3(0.0, 0.0, 0.0);\n";
        out << indent << "    float  bestS      = 0.0;\n";
        out << indent << "    float3 bestRight  = float3(1.0, 0.0, 0.0);\n";
        out << indent << "    float3 bestUp     = float3(0.0, 1.0, 0.0);\n";
        out << indent << "    for (uint s = 0u; s < ch.meta.y; s++)\n";
        out << indent << "    {\n";
        out << indent << "        SdfGpuCurveSegment seg = sdfCurveSegments[ch.meta.x + s];\n";
        out << indent << "        float  h      = clamp(dot(_p - seg.pointA_invBaDot.xyz, seg.ba_arcStart.xyz) * seg.pointA_invBaDot.w, 0.0, 1.0);\n";
        out << indent << "        float3 segPt  = seg.pointA_invBaDot.xyz + seg.ba_arcStart.xyz * h;\n";
        out << indent << "        float3 diff   = _p - segPt;\n";
        out << indent << "        float  distSq = dot(diff, diff);\n";
        out << indent << "        if (distSq < bestDistSq)\n";
        out << indent << "        {\n";
        out << indent << "            bestDistSq = distSq;\n";
        out << indent << "            bestPt     = segPt;\n";
        out << indent << "            bestS      = seg.ba_arcStart.w + seg.rightA_ds.w * h;\n";
        out << indent << "            bestRight  = seg.rightA_ds.xyz + seg.dRight.xyz * h;\n";
        out << indent << "            bestUp     = seg.upA.xyz + seg.dUp.xyz * h;\n";
        out << indent << "        }\n";
        out << indent << "    }\n";
        out << indent << "    float  bestDist = sqrt(bestDistSq);\n";
        out << indent << "    float3 rel      = _p - bestPt;\n";
        out << indent << "    float3 rAxis    = bestRight / max(length(bestRight), 1e-6);\n";
        out << indent << "    float3 uAxis    = bestUp / max(length(bestUp), 1e-6);\n";
        out << indent
            << "    return _csdfBody(_p, bestS * ch.lengths.y, bestS, ch.lengths.x, dot(rel, rAxis), dot(rel, uAxis), bestDist, (ch.lengths.z + bestS) * ch.lengths.w, float(ch.meta.z), "
               "float(ch.meta.w));\n";
        out << indent << "}\n\n";

        out << indent << "void " << nodeSdf.getFormula().getName() << "(float input[3], out float output[1])\n";
        out << indent << "{\n";
        out << indent << "    float3 _p = float3(input[0], input[1], input[2]);\n";
        out << indent << "    SdfGpuGridHeader gh = sdfCurveGridHeaders[" << curveSetIdx << "u];\n";
        out << indent << "    if (gh.gridDim.x == 0u)\n";
        out << indent << "    {\n";
        out << indent << "        output[0] = _csdfBody(_p, 0.0, 0.0, 0.0, _p.x, _p.y, length(_p), 0.0, 0.0, 0.0);\n";
        out << indent << "        return;\n";
        out << indent << "    }\n";
        out << indent << "    float3 gridSize = float3(gh.gridDim.xyz) / max(gh.invCellSize.xyz, float3(1e-6));\n";
        out << indent << "    float3 gridMax  = gh.gridMin.xyz + gridSize;\n";
        out << indent << "    float3 outQ     = max(gh.gridMin.xyz - _p, max(_p - gridMax, float3(0.0)));\n";
        out << indent << "    float  outDist  = length(outQ);\n";
        out << indent << "    if (outDist > 0.0)\n";
        out << indent << "    {\n";
        out << indent << "        output[0] = outDist;\n";
        out << indent << "        return;\n";
        out << indent << "    }\n";
        out << indent << "    int3 coord = clamp(int3(floor((_p - gh.gridMin.xyz) * gh.invCellSize.xyz)), int3(0, 0, 0), int3(gh.gridDim.xyz) - int3(1, 1, 1));\n";
        out << indent << "    uint cellIdx = gh.gridDim.w + uint(coord.x) + uint(coord.y) * gh.gridDim.x + uint(coord.z) * gh.gridDim.x * gh.gridDim.y;\n";
        out << indent << "    SdfGpuGridCell cell = sdfCurveGridCells[cellIdx];\n";
        out << indent << "    if (cell.curveCount == 0u)\n";
        out << indent << "    {\n";
        out << indent << "        output[0] = cell.emptyDist;\n";
        out << indent << "        return;\n";
        out << indent << "    }\n";
        out << indent << "    float result = 1e9;\n";
        out << indent << "    bool  hasRes = false;\n";
        out << indent << "    for (uint i = 0u; i < cell.curveCount; i++)\n";
        out << indent << "    {\n";
        out << indent << "        uint cIdx = sdfCurveGridIndices[cell.listOffset + i];\n";
        out << indent << "        SdfGpuCurveHeader ch = sdfCurveHeaders[cIdx];\n";
        out << indent << "        float  bestDistSq = 1e20;\n";
        out << indent << "        float3 bestPt     = float3(0.0, 0.0, 0.0);\n";
        out << indent << "        float  bestS      = 0.0;\n";
        out << indent << "        float3 bestRight  = float3(1.0, 0.0, 0.0);\n";
        out << indent << "        float3 bestUp     = float3(0.0, 1.0, 0.0);\n";
        out << indent << "        for (uint s = 0u; s < ch.meta.y; s++)\n";
        out << indent << "        {\n";
        out << indent << "            SdfGpuCurveSegment seg = sdfCurveSegments[ch.meta.x + s];\n";
        out << indent << "            float  h      = clamp(dot(_p - seg.pointA_invBaDot.xyz, seg.ba_arcStart.xyz) * seg.pointA_invBaDot.w, 0.0, 1.0);\n";
        out << indent << "            float3 segPt  = seg.pointA_invBaDot.xyz + seg.ba_arcStart.xyz * h;\n";
        out << indent << "            float3 diff   = _p - segPt;\n";
        out << indent << "            float  distSq = dot(diff, diff);\n";
        out << indent << "            if (distSq < bestDistSq)\n";
        out << indent << "            {\n";
        out << indent << "                bestDistSq = distSq;\n";
        out << indent << "                bestPt     = segPt;\n";
        out << indent << "                bestS      = seg.ba_arcStart.w + seg.rightA_ds.w * h;\n";
        out << indent << "                bestRight  = seg.rightA_ds.xyz + seg.dRight.xyz * h;\n";
        out << indent << "                bestUp     = seg.upA.xyz + seg.dUp.xyz * h;\n";
        out << indent << "            }\n";
        out << indent << "        }\n";
        out << indent << "        float bestDist    = sqrt(bestDistSq);\n";
        out << indent << "        float capsuleDist = bestDist - ch.bounds.x;\n";
        out << indent << "        bool  useSmooth   = (ch.bounds.y > 0.0) && (ch.meta.w > 1u);\n";
        out << indent << "        if (!useSmooth && capsuleDist > 0.0 && capsuleDist >= result)\n";
        out << indent << "        {\n";
        out << indent << "            continue;\n";
        out << indent << "        }\n";
        out << indent << "        if (capsuleDist > 0.02)\n";
        out << indent << "        {\n";
        out << indent << "            result = min(result, capsuleDist);\n";
        out << indent << "            continue;\n";
        out << indent << "        }\n";
        out << indent << "        float3 rel   = _p - bestPt;\n";
        out << indent << "        float3 rAxis = bestRight / max(length(bestRight), 1e-6);\n";
        out << indent << "        float3 uAxis = bestUp / max(length(bestUp), 1e-6);\n";
        out << indent
            << "        float  cVal  = _csdfBody(_p, bestS * ch.lengths.y, bestS, ch.lengths.x, dot(rel, rAxis), dot(rel, uAxis), bestDist, (ch.lengths.z + bestS) * ch.lengths.w, "
               "float(ch.meta.z), float(ch.meta.w));\n";
        out << indent << "        if (useSmooth && hasRes)\n";
        out << indent << "        {\n";
        out << indent << "            result = _csdfSmoothMin(result, cVal, ch.bounds.y);\n";
        out << indent << "        }\n";
        out << indent << "        else\n";
        out << indent << "        {\n";
        out << indent << "            result = min(result, cVal);\n";
        out << indent << "            hasRes = true;\n";
        out << indent << "        }\n";
        out << indent << "    }\n";
        out << indent << "    if (result > 0.0)\n";
        out << indent << "    {\n";
        out << indent << "        result = min(result, max(gh.gridMin.w, 0.04));\n";
        out << indent << "    }\n";
        out << indent << "    output[0] = result;\n";
        out << indent << "}\n";
    }

    void SdfSlangBuilder::emitSlangChildNode(std::ostringstream&  out,
                                             const CADacomb::Sdf& childSdf,
                                             size_t&              numberOffset,
                                             size_t&              gradientOffset,
                                             size_t&              transformOffset,
                                             size_t&              curveSetOffset,
                                             size_t&              nodeCounter,
                                             size_t&              outEvalId,
                                             size_t&              outTransformIdx,
                                             std::vector<size_t>& outCurveSetNodeIds)
    {
        std::vector<std::pair<size_t, size_t>> addRefs;
        std::vector<std::pair<size_t, size_t>> subRefs;
        std::vector<std::pair<size_t, size_t>> intRefs;
        auto                                   emitBin = [&](const std::map<std::string, std::pair<std::shared_ptr<CADacomb::Sdf>, glm::dmat4>>& bin, std::vector<std::pair<size_t, size_t>>& refs)
        {
            refs.reserve(bin.size());
            for (const auto& [grandchildName, grandchildEntry] : bin)
            {
                if (!grandchildEntry.first)
                {
                    continue;
                }
                size_t evalId       = 0;
                size_t transformIdx = 0;
                emitSlangChildNode(out, *grandchildEntry.first, numberOffset, gradientOffset, transformOffset, curveSetOffset, nodeCounter, evalId, transformIdx, outCurveSetNodeIds);
                refs.emplace_back(evalId, transformIdx);
            }
        };
        emitBin(childSdf.getAddChildren(), addRefs);
        emitBin(childSdf.getSubtractChildren(), subRefs);
        emitBin(childSdf.getIntersectChildren(), intRefs);

        size_t myNodeId = nodeCounter++;

        for (const auto& [numName, numVal] : childSdf.getNumbers())
        {
            out << "#define " << numName << " (sdfNumbers[" << numberOffset << "u])\n";
            numberOffset++;
        }

        out << "namespace _sdfNode_" << myNodeId << "\n{\n";
        for (const auto& [gradName, gradVal] : childSdf.getGradients())
        {
            out << "    float " << gradName << "(float t)\n";
            out << "    {\n";
            out << "        return _sampleSdfGradient(" << gradientOffset << "u, t);\n";
            out << "    }\n";
            gradientOffset++;
        }
        if (childSdf.hasCurveData())
        {
            size_t myCurveSetIdx = curveSetOffset++;
            outCurveSetNodeIds.push_back(myNodeId);
            emitCurveNodeCode(out, childSdf, myCurveSetIdx, "    ");
        }
        else
        {
            out << FormulaSlangEmitter::emit(childSdf.getFormula());
        }
        out << "}\n";

        for (const auto& [numName, numVal] : childSdf.getNumbers())
        {
            out << "#undef " << numName << "\n";
        }

        size_t myTransformIdx = transformOffset++;
        out << "float _sdfChildEval_" << myNodeId << "(float3 pParent)\n";
        out << "{\n";
        out << "    float3 p = mul(sdfChildTransforms[" << myTransformIdx << "u].invTransform, float4(pParent, 1.0)).xyz;\n";
        out << "    float inp[3] = { p.x, p.y, p.z };\n";
        out << "    float outp[1];\n";
        out << "    _sdfNode_" << myNodeId << "::" << childSdf.getFormula().getName() << "(inp, outp);\n";
        auto emitCombineCalls = [&out](const std::vector<std::pair<size_t, size_t>>& refs)
        {
            for (const auto& [evalId, transformIdx] : refs)
            {
                out << "    if (sdfChildTransforms[" << transformIdx << "u].params.x >= 0.5)\n";
                out << "    {\n";
                out << "        outp[0] = _sdfCsgCombine(outp[0], _sdfChildEval_" << evalId << "(p), sdfChildTransforms[" << transformIdx << "u].params);\n";
                out << "    }\n";
            }
        };
        emitCombineCalls(addRefs);
        emitCombineCalls(subRefs);
        emitCombineCalls(intRefs);
        out << "    return outp[0];\n";
        out << "}\n\n";

        outEvalId       = myNodeId;
        outTransformIdx = myTransformIdx;
    }

    std::string SdfSlangBuilder::emitSlangSdfModule(const CADacomb::Sdf& sdf, uint32_t bindingStart)
    {
        std::ostringstream out;
        out << R"SLANG(struct SdfGpuChildData
{
    float4x4 invTransform;
    float4   params;
};

struct SdfGpuCurveHeader
{
    uint4  meta;
    float4 lengths;
    float4 bounds;
};

struct SdfGpuCurveSegment
{
    float4 pointA_invBaDot;
    float4 ba_arcStart;
    float4 rightA_ds;
    float4 dRight;
    float4 upA;
    float4 dUp;
};

struct SdfGpuGridHeader
{
    float4 gridMin;
    float4 invCellSize;
    uint4  gridDim;
};

struct SdfGpuGridCell
{
    uint  listOffset;
    uint  curveCount;
    float emptyDist;
    uint  pad;
};

)SLANG";

        out << "[[vk::binding(" << (bindingStart + 0u) << ", 0)]] StructuredBuffer<float>              sdfNumbers;\n";
        out << "[[vk::binding(" << (bindingStart + 1u) << ", 0)]] StructuredBuffer<uint4>              sdfGradientHeaders;\n";
        out << "[[vk::binding(" << (bindingStart + 2u) << ", 0)]] StructuredBuffer<float4>             sdfGradientStops;\n";
        out << "[[vk::binding(" << (bindingStart + 3u) << ", 0)]] StructuredBuffer<SdfGpuChildData>    sdfChildTransforms;\n";
        out << "[[vk::binding(" << (bindingStart + 4u) << ", 0)]] StructuredBuffer<SdfGpuCurveHeader>  sdfCurveHeaders;\n";
        out << "[[vk::binding(" << (bindingStart + 5u) << ", 0)]] StructuredBuffer<SdfGpuCurveSegment> sdfCurveSegments;\n";
        out << "[[vk::binding(" << (bindingStart + 6u) << ", 0)]] StructuredBuffer<SdfGpuGridHeader>   sdfCurveGridHeaders;\n";
        out << "[[vk::binding(" << (bindingStart + 7u) << ", 0)]] StructuredBuffer<SdfGpuGridCell>     sdfCurveGridCells;\n";
        out << "[[vk::binding(" << (bindingStart + 8u) << ", 0)]] StructuredBuffer<uint>               sdfCurveGridIndices;\n\n";

        out << R"SLANG(float _sampleSdfGradient(uint index, float t)
{
    uint4 header    = sdfGradientHeaders[index];
    uint  offset    = header.x;
    uint  count     = header.y;
    uint  curveType = header.z;
    if (count == 0u)
    {
        return 0.0;
    }
    float4 first = sdfGradientStops[offset];
    if (count == 1u || t <= first.x)
    {
        return first.y;
    }
    float4 last = sdfGradientStops[offset + count - 1u];
    if (t >= last.x)
    {
        return last.y;
    }

    uint idx = 0u;
    for (uint i = 0u; i + 1u < count; i++)
    {
        if (t < sdfGradientStops[offset + i + 1u].x)
        {
            idx = i;
            break;
        }
    }

    float4 a    = sdfGradientStops[offset + idx];
    float4 b    = sdfGradientStops[offset + idx + 1u];
    float  span = max(b.x - a.x, 1e-7);
    float  s    = (t - a.x) / span;

    if (curveType == 0u)
    {
        return a.y;
    }
    if (curveType == 7u || curveType == 8u)
    {
        float s2 = s * s;
        float s3 = s2 * s;
        return (2.0 * s3 - 3.0 * s2 + 1.0) * a.y + (s3 - 2.0 * s2 + s) * span * a.z + (-2.0 * s3 + 3.0 * s2) * b.y + (s3 - s2) * span * b.z;
    }

    float e = s;
    if (curveType == 2u)
    {
        e = s * s * (3.0 - 2.0 * s);
    }
    else if (curveType == 3u)
    {
        e = s * s * s * (s * (s * 6.0 - 15.0) + 10.0);
    }
    else if (curveType == 4u)
    {
        e = s * s * s;
    }
    else if (curveType == 5u)
    {
        float o = 1.0 - s;
        e       = 1.0 - o * o * o;
    }
    else if (curveType == 6u)
    {
        float r = -2.0 * s + 2.0;
        e       = s < 0.5 ? 4.0 * s * s * s : 1.0 - r * r * r * 0.5;
    }
    return lerp(a.y, b.y, e);
}

float _sdfCsgCombine(float a, float b, float4 params)
{
    if (params.x < 0.5)
    {
        return a;
    }
    float k = params.y;
    if (params.z < 0.5)
    {
        if (k <= 0.0)
        {
            return min(a, b);
        }
        float h = clamp(0.5 + 0.5 * (b - a) / k, 0.0, 1.0);
        return lerp(b, a, h) - k * h * (1.0 - h);
    }
    if (params.z < 1.5)
    {
        if (k <= 0.0)
        {
            return max(a, -b);
        }
        float h = clamp(0.5 - 0.5 * (a + b) / k, 0.0, 1.0);
        return lerp(a, -b, h) + k * h * (1.0 - h);
    }
    if (k <= 0.0)
    {
        return max(a, b);
    }
    float h = clamp(0.5 - 0.5 * (b - a) / k, 0.0, 1.0);
    return lerp(b, a, h) + k * h * (1.0 - h);
}

)SLANG";

        size_t                                 numberOffset    = 0;
        size_t                                 gradientOffset  = 0;
        size_t                                 transformOffset = 0;
        size_t                                 curveSetOffset  = 0;
        size_t                                 nodeCounter     = 0;
        std::vector<size_t>                    curveSetNodeIds;
        std::vector<std::pair<size_t, size_t>> addRefs;
        std::vector<std::pair<size_t, size_t>> subRefs;
        std::vector<std::pair<size_t, size_t>> intRefs;
        auto                                   emitRootBin = [&](const std::map<std::string, std::pair<std::shared_ptr<CADacomb::Sdf>, glm::dmat4>>& bin, std::vector<std::pair<size_t, size_t>>& refs)
        {
            refs.reserve(bin.size());
            for (const auto& [childName, childEntry] : bin)
            {
                if (!childEntry.first)
                {
                    continue;
                }
                size_t evalId       = 0;
                size_t transformIdx = 0;
                emitSlangChildNode(out, *childEntry.first, numberOffset, gradientOffset, transformOffset, curveSetOffset, nodeCounter, evalId, transformIdx, curveSetNodeIds);
                refs.emplace_back(evalId, transformIdx);
            }
        };
        emitRootBin(sdf.getAddChildren(), addRefs);
        emitRootBin(sdf.getSubtractChildren(), subRefs);
        emitRootBin(sdf.getIntersectChildren(), intRefs);

        for (const auto& [numName, numVal] : sdf.getNumbers())
        {
            out << "#define " << numName << " (sdfNumbers[" << numberOffset << "u])\n";
            numberOffset++;
        }
        if (!sdf.getNumbers().empty())
        {
            out << "\n";
        }

        for (const auto& [gradName, gradVal] : sdf.getGradients())
        {
            out << "float " << gradName << "(float t)\n";
            out << "{\n";
            out << "    return _sampleSdfGradient(" << gradientOffset << "u, t);\n";
            out << "}\n\n";
            gradientOffset++;
        }

        bool rootHasCurveSet = sdf.hasCurveData();
        if (rootHasCurveSet)
        {
            size_t rootCurveSetIdx = curveSetOffset++;
            emitCurveNodeCode(out, sdf, rootCurveSetIdx, "");
        }
        else
        {
            out << FormulaSlangEmitter::emit(sdf.getFormula()) << "\n";
        }

        for (const auto& [numName, numVal] : sdf.getNumbers())
        {
            out << "#undef " << numName << "\n";
        }

        out << "\nfloat _evalCurveSetSingle(uint setIdx, uint curveHeaderIdx, float3 p)\n{\n";
        for (size_t i = 0; i < curveSetNodeIds.size(); i++)
        {
            out << "    if (setIdx == " << i << "u) { return _sdfNode_" << curveSetNodeIds[i] << "::_evalSingleCurve(curveHeaderIdx, p); }\n";
        }
        if (rootHasCurveSet)
        {
            out << "    if (setIdx == " << curveSetNodeIds.size() << "u) { return _evalSingleCurve(curveHeaderIdx, p); }\n";
        }
        out << "    return 1e9;\n";
        out << "}\n\n";

        out << "float _sampleSdf(float3 p, float keepAliveZero)\n{\n";
        out << "    float inp[3] = { p.x, p.y, p.z };\n";
        out << "    float outp[1];\n";
        out << "    " << sdf.getFormula().getName() << "(inp, outp);\n";
        auto emitRootCombineCalls = [&out](const std::vector<std::pair<size_t, size_t>>& refs)
        {
            for (const auto& [evalId, transformIdx] : refs)
            {
                out << "    if (sdfChildTransforms[" << transformIdx << "u].params.x >= 0.5)\n";
                out << "    {\n";
                out << "        outp[0] = _sdfCsgCombine(outp[0], _sdfChildEval_" << evalId << "(p), sdfChildTransforms[" << transformIdx << "u].params);\n";
                out << "    }\n";
            }
        };
        emitRootCombineCalls(addRefs);
        emitRootCombineCalls(subRefs);
        emitRootCombineCalls(intRefs);
        out << "    float keepAlive = sdfNumbers[0] + float(sdfGradientHeaders[0].x) + sdfGradientStops[0].x + sdfChildTransforms[0].invTransform[0][0]\n";
        out << "                    + float(sdfCurveHeaders[0].meta.x) + sdfCurveSegments[0].pointA_invBaDot.x + sdfCurveGridHeaders[0].gridMin.x\n";
        out << "                    + float(sdfCurveGridCells[0].listOffset) + float(sdfCurveGridIndices[0]);\n";
        out << "    return outp[0] + keepAlive * keepAliveZero;\n";
        out << "}\n";

        return out.str();
    }

    std::string SdfSlangBuilder::emitSlangGridPruneShader(const CADacomb::Sdf& sdf)
    {
        std::ostringstream out;
        out << R"SLANG(struct SdfPruneParams
{
    uint  jobCount;
    float safetyScale;
    float pad0;
    float pad1;
};

[[vk::binding(0, 0)]] ConstantBuffer<SdfPruneParams> pruneParams;
)SLANG";
        out << emitSlangSdfModule(sdf, 1u);
        out << R"SLANG(
[[vk::binding(10, 0)]] StructuredBuffer<uint4>  pruneJobs;
[[vk::binding(11, 0)]] RWStructuredBuffer<uint> pruneKeep;

[shader("compute")]
[numthreads(64, 1, 1)]
void main(uint3 dispatchThreadId : SV_DispatchThreadID)
{
    uint idx = dispatchThreadId.x;
    if (idx >= pruneParams.jobCount)
    {
        return;
    }

    uint4            job     = pruneJobs[idx];
    uint             setIdx  = job.x;
    uint             localId = job.y;
    uint             cIdx    = job.z;
    SdfGpuGridHeader gh      = sdfCurveGridHeaders[setIdx];

    uint nx = max(gh.gridDim.x, 1u);
    uint ny = max(gh.gridDim.y, 1u);
    uint x  = localId % nx;
    uint y  = (localId / nx) % ny;
    uint z  = localId / (nx * ny);

    float3 cellSize   = float3(1.0) / max(gh.invCellSize.xyz, float3(1e-6));
    float3 cellMin    = gh.gridMin.xyz + float3(float(x), float(y), float(z)) * cellSize;
    float3 cellCenter = cellMin + cellSize * 0.5;

    float d         = _evalCurveSetSingle(setIdx, cIdx, cellCenter);
    float keepAlive = (sdfNumbers[0] + float(sdfGradientHeaders[0].x) + sdfGradientStops[0].x + sdfChildTransforms[0].invTransform[0][0]
                     + float(sdfCurveHeaders[0].meta.x) + sdfCurveSegments[0].pointA_invBaDot.x + sdfCurveGridHeaders[0].gridMin.x
                     + float(sdfCurveGridCells[0].listOffset) + float(sdfCurveGridIndices[0])) * pruneParams.pad0;
    float halfDiag  = gh.gridMin.w;
    float blendPad  = sdfCurveHeaders[cIdx].bounds.y;
    float threshold = halfDiag * pruneParams.safetyScale + blendPad + 0.02;

    uint keep = ((d + keepAlive) <= threshold) ? 1u : 0u;
    if (keep == 0u && d <= halfDiag * 6.0 + blendPad + 0.02)
    {
        float cornerThresh = halfDiag * 1.25 + blendPad + 0.02;
        for (uint corner = 0u; corner < 8u; corner++)
        {
            float3 off = float3((corner & 1u) != 0u ? cellSize.x : 0.0,
                                (corner & 2u) != 0u ? cellSize.y : 0.0,
                                (corner & 4u) != 0u ? cellSize.z : 0.0);
            float dc = _evalCurveSetSingle(setIdx, cIdx, cellMin + off);
            if (dc <= cornerThresh)
            {
                keep = 1u;
                break;
            }
        }
    }

    pruneKeep[idx] = keep;
}
)SLANG";
        return out.str();
    }

    void SdfSlangBuilder::collectInputsPostOrder(const CADacomb::Sdf& sdf, SdfGpuInputs& outInputs, uint32_t gridMaxDim)
    {
        auto collectBin = [&](const std::map<std::string, std::pair<std::shared_ptr<CADacomb::Sdf>, glm::dmat4>>& bin, float opCode)
        {
            for (const auto& [childName, childEntry] : bin)
            {
                if (!childEntry.first)
                {
                    continue;
                }
                collectInputsPostOrder(*childEntry.first, outInputs, gridMaxDim);
                SdfGpuChildData gpuChild;
                gpuChild.invTransform = glm::mat4(childEntry.second);
                gpuChild.params       = glm::vec4(childEntry.first->isEnabled() ? 1.0f : 0.0f, static_cast<float>(childEntry.first->getSmoothness()), opCode, 0.0f);
                outInputs.childTransforms.push_back(gpuChild);
            }
        };
        collectBin(sdf.getAddChildren(), 0.0f);
        collectBin(sdf.getSubtractChildren(), 1.0f);
        collectBin(sdf.getIntersectChildren(), 2.0f);

        for (const auto& [numName, numVal] : sdf.getNumbers())
        {
            outInputs.numbers.push_back(static_cast<float>(numVal));
        }

        for (const auto& [gradName, gradient] : sdf.getGradients())
        {
            const auto& stops   = gradient.getStops();
            uint32_t    offset  = static_cast<uint32_t>(outInputs.gradientStops.size());
            uint32_t    count   = static_cast<uint32_t>(stops.size());
            uint32_t    curveId = static_cast<uint32_t>(gradient.getInterpolation());
            outInputs.gradientHeaders.emplace_back(offset, count, curveId, 0u);

            std::vector<double> positions;
            std::vector<double> values;
            positions.reserve(stops.size());
            values.reserve(stops.size());
            for (const auto& stop : stops)
            {
                positions.push_back(stop.getPosition());
                values.push_back(stop.getValue());
            }

            bool needTangents = (stops.size() >= 2) && (gradient.getInterpolation() == CADacomb::Interpolation::InterpolationCurve::MonotoneCubic ||
                                                        gradient.getInterpolation() == CADacomb::Interpolation::InterpolationCurve::CatmullRom);
            for (size_t s = 0; s < stops.size(); s++)
            {
                float tangentVal = needTangents ? static_cast<float>(CADacomb::Interpolation::CurveInterpolator::tangent(positions, values, s, gradient.getInterpolation())) : 0.0f;
                outInputs.gradientStops.emplace_back(static_cast<float>(positions[s]), static_cast<float>(values[s]), tangentVal, 0.0f);
            }
        }

        if (sdf.hasCurveData())
        {
            const CADacomb::SdfCurveData& cd           = sdf.getCurveData();
            uint32_t                      curveBaseIdx = static_cast<uint32_t>(outInputs.curveHeaders.size());
            outInputs.curveSetCurveOffsets.push_back(curveBaseIdx);

            const auto&    curves      = cd.getCurves();
            const double   invTotalLen = 1.0 / std::max(cd.getTotalLength(), 1e-6);
            const double   padBound    = cd.getPadding() + cd.getSmoothBlend();
            const uint32_t curveCount  = static_cast<uint32_t>(curves.size());

            for (size_t c = 0; c < curves.size(); c++)
            {
                const CADacomb::SdfCurveEntry& sc        = curves[c];
                uint32_t                       segOffset = static_cast<uint32_t>(outInputs.curveSegments.size());
                uint32_t                       segCount  = 0u;

                for (size_t k = 0; k + 1 < sc.frames.size(); k++)
                {
                    const CADacomb::SdfCurveFrame& fa    = sc.frames[k];
                    const CADacomb::SdfCurveFrame& fb    = sc.frames[k + 1];
                    glm::dvec3                     ba    = fb.point - fa.point;
                    double                         baDot = glm::dot(ba, ba);
                    if (baDot <= 1e-12)
                    {
                        continue;
                    }
                    SdfGpuCurveSegment seg;
                    seg.pointA_invBaDot = glm::vec4(glm::vec3(fa.point), static_cast<float>(1.0 / baDot));
                    seg.ba_arcStart     = glm::vec4(glm::vec3(ba), static_cast<float>(fa.arcLength));
                    seg.rightA_ds       = glm::vec4(glm::vec3(fa.right), static_cast<float>(fb.arcLength - fa.arcLength));
                    seg.dRight          = glm::vec4(glm::vec3(fb.right - fa.right), 0.0f);
                    seg.upA             = glm::vec4(glm::vec3(fa.up), 0.0f);
                    seg.dUp             = glm::vec4(glm::vec3(fb.up - fa.up), 0.0f);
                    outInputs.curveSegments.push_back(seg);
                    segCount++;
                }

                SdfGpuCurveHeader ch;
                ch.meta    = glm::uvec4(segOffset, segCount, static_cast<uint32_t>(c), curveCount);
                ch.lengths = glm::vec4(static_cast<float>(sc.length), static_cast<float>(1.0 / std::max(sc.length, 1e-6)), static_cast<float>(sc.globalStart), static_cast<float>(invTotalLen));
                ch.bounds  = glm::vec4(static_cast<float>(padBound), static_cast<float>(cd.getSmoothBlend()), 0.0f, 0.0f);
                outInputs.curveHeaders.push_back(ch);
            }

            CADacomb::SdfCurveGrid grid = cd.buildCullingGrid(gridMaxDim);
            if (curves.empty())
            {
                grid.dim = glm::uvec3(0u, 0u, 0u);
            }
            outInputs.cpuGrids.push_back(std::move(grid));
        }
    }

    void SdfSlangBuilder::rebuildGridBuffersFromCpuGrids(SdfGpuInputs& inputs)
    {
        inputs.gridHeaders.clear();
        inputs.gridCells.clear();
        inputs.gridIndices.clear();

        for (size_t s = 0; s < inputs.cpuGrids.size(); s++)
        {
            const CADacomb::SdfCurveGrid& grid         = inputs.cpuGrids[s];
            uint32_t                      curveBaseIdx = inputs.curveSetCurveOffsets[s];
            uint32_t                      cellOffset   = static_cast<uint32_t>(inputs.gridCells.size());

            SdfGpuGridHeader gh;
            float            cellHalfDiag = 0.5f * glm::length(grid.cellSize);
            gh.gridMin                    = glm::vec4(grid.gridMin, cellHalfDiag);
            gh.invCellSize                = glm::vec4(grid.invCellSize, 0.0f);
            gh.gridDim                    = glm::uvec4(grid.dim.x, grid.dim.y, grid.dim.z, cellOffset);
            inputs.gridHeaders.push_back(gh);

            if (grid.dim.x == 0u)
            {
                continue;
            }

            for (const CADacomb::SdfCurveGridCell& c : grid.cells)
            {
                SdfGpuGridCell gpuCell;
                gpuCell.listOffset = static_cast<uint32_t>(inputs.gridIndices.size());
                gpuCell.curveCount = c.curveCount;
                gpuCell.emptyDist  = c.emptyDist;
                gpuCell.pad        = 0u;
                inputs.gridCells.push_back(gpuCell);

                for (uint32_t k = 0u; k < c.curveCount; k++)
                {
                    uint32_t localCurveIdx = grid.curveIndices[c.listOffset + k];
                    inputs.gridIndices.push_back(curveBaseIdx + localCurveIdx);
                }
            }
        }

        if (inputs.gridHeaders.empty())
        {
            inputs.gridHeaders.emplace_back();
        }
        if (inputs.gridCells.empty())
        {
            inputs.gridCells.emplace_back();
        }
        if (inputs.gridIndices.empty())
        {
            inputs.gridIndices.push_back(0u);
        }
    }

    void SdfSlangBuilder::collectInputs(const CADacomb::Sdf& sdf, SdfGpuInputs& outInputs, uint32_t gridMaxDim)
    {
        outInputs.numbers.clear();
        outInputs.gradientHeaders.clear();
        outInputs.gradientStops.clear();
        outInputs.childTransforms.clear();
        outInputs.curveHeaders.clear();
        outInputs.curveSegments.clear();
        outInputs.gridHeaders.clear();
        outInputs.gridCells.clear();
        outInputs.gridIndices.clear();
        outInputs.cpuGrids.clear();
        outInputs.curveSetCurveOffsets.clear();

        collectInputsPostOrder(sdf, outInputs, gridMaxDim);

        if (outInputs.numbers.empty())
        {
            outInputs.numbers.push_back(0.0f);
        }
        if (outInputs.gradientHeaders.empty())
        {
            outInputs.gradientHeaders.emplace_back(0u, 0u, 0u, 0u);
        }
        if (outInputs.gradientStops.empty())
        {
            outInputs.gradientStops.emplace_back(0.0f, 0.0f, 0.0f, 0.0f);
        }
        if (outInputs.childTransforms.empty())
        {
            outInputs.childTransforms.emplace_back();
        }
        if (outInputs.curveHeaders.empty())
        {
            outInputs.curveHeaders.emplace_back();
        }
        if (outInputs.curveSegments.empty())
        {
            outInputs.curveSegments.emplace_back();
        }

        rebuildGridBuffersFromCpuGrids(outInputs);
    }
}
