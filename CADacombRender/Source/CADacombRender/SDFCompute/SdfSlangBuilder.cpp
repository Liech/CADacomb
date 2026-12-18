#include "CADacombRender/SDFCompute/SdfSlangBuilder.h"

#include "CADacomb/Math/Interpolation/CurveInterpolator.h"
#include "CADacombRender/Formula/FormulaSlangEmitter.h"

#include <utility>

namespace CADacomb::Render
{
    std::mutex SdfSlangBuilder::computeMutex;

    SdfSlangBuilder::SdfSlangBuilder() {}

    SdfSlangBuilder::~SdfSlangBuilder() {}

    std::mutex& SdfSlangBuilder::getComputeMutex()
    {
        return computeMutex;
    }

    void SdfSlangBuilder::emitSlangChildNode(std::ostringstream&  out,
                                             const CADacomb::Sdf& childSdf,
                                             size_t&              numberOffset,
                                             size_t&              gradientOffset,
                                             size_t&              transformOffset,
                                             size_t&              nodeCounter,
                                             size_t&              outEvalId)
    {
        std::vector<std::pair<std::string, size_t>> grandchildEvalIds;
        grandchildEvalIds.reserve(childSdf.getChildren().size());
        for (const auto& [grandchildName, grandchildEntry] : childSdf.getChildren())
        {
            size_t evalId = 0;
            emitSlangChildNode(out, *grandchildEntry.first, numberOffset, gradientOffset, transformOffset, nodeCounter, evalId);
            grandchildEvalIds.emplace_back(grandchildName, evalId);
        }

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
        for (const auto& [grandchildName, evalId] : grandchildEvalIds)
        {
            out << "    float " << grandchildName << "(float3 p)\n";
            out << "    {\n";
            out << "        return _sdfChildEval_" << evalId << "(p);\n";
            out << "    }\n";
        }
        out << FormulaSlangEmitter::emit(childSdf.getFormula());
        out << "}\n";

        for (const auto& [numName, numVal] : childSdf.getNumbers())
        {
            out << "#undef " << numName << "\n";
        }

        size_t myTransformIdx = transformOffset++;
        out << "float _sdfChildEval_" << myNodeId << "(float3 pParent)\n";
        out << "{\n";
        out << "    float3 p = mul(sdfChildTransforms[" << myTransformIdx << "u], float4(pParent, 1.0)).xyz;\n";
        out << "    float inp[3] = { p.x, p.y, p.z };\n";
        out << "    float outp[1];\n";
        out << "    _sdfNode_" << myNodeId << "::" << childSdf.getFormula().getName() << "(inp, outp);\n";
        out << "    return outp[0];\n";
        out << "}\n\n";

        outEvalId = myNodeId;
    }

    std::string SdfSlangBuilder::emitSlangSdfModule(const CADacomb::Sdf& sdf, uint32_t bindingStart)
    {
        std::ostringstream out;
        out << "[[vk::binding(" << bindingStart << ", 0)]] StructuredBuffer<float>    sdfNumbers;\n";
        out << "[[vk::binding(" << (bindingStart + 1u) << ", 0)]] StructuredBuffer<uint4>    sdfGradientHeaders;\n";
        out << "[[vk::binding(" << (bindingStart + 2u) << ", 0)]] StructuredBuffer<float4>   sdfGradientStops;\n";
        out << "[[vk::binding(" << (bindingStart + 3u) << ", 0)]] StructuredBuffer<float4x4> sdfChildTransforms;\n\n";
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

)SLANG";

        size_t                                      numberOffset    = 0;
        size_t                                      gradientOffset  = 0;
        size_t                                      transformOffset = 0;
        size_t                                      nodeCounter     = 0;
        std::vector<std::pair<std::string, size_t>> childEvalIds;
        childEvalIds.reserve(sdf.getChildren().size());
        for (const auto& [childName, childEntry] : sdf.getChildren())
        {
            size_t evalId = 0;
            emitSlangChildNode(out, *childEntry.first, numberOffset, gradientOffset, transformOffset, nodeCounter, evalId);
            childEvalIds.emplace_back(childName, evalId);
        }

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

        for (const auto& [childName, evalId] : childEvalIds)
        {
            out << "float " << childName << "(float3 p)\n";
            out << "{\n";
            out << "    return _sdfChildEval_" << evalId << "(p);\n";
            out << "}\n\n";
        }

        out << FormulaSlangEmitter::emit(sdf.getFormula()) << "\n";
        for (const auto& [numName, numVal] : sdf.getNumbers())
        {
            out << "#undef " << numName << "\n";
        }

        out << "float _sampleSdf(float3 p, float keepAliveZero)\n{\n";
        out << "    float inp[3] = { p.x, p.y, p.z };\n";
        out << "    float outp[1];\n";
        out << "    " << sdf.getFormula().getName() << "(inp, outp);\n";
        out << "    return outp[0] + (sdfNumbers[0] + float(sdfGradientHeaders[0].x) + sdfGradientStops[0].x + sdfChildTransforms[0][0][0]) * keepAliveZero;\n";
        out << "}\n";

        return out.str();
    }

    void SdfSlangBuilder::collectInputsPostOrder(const CADacomb::Sdf&     sdf,
                                                 std::vector<float>&      outNumbers,
                                                 std::vector<glm::uvec4>& outGradientHeaders,
                                                 std::vector<glm::vec4>&  outGradientStops,
                                                 std::vector<glm::mat4>&  outChildTransforms)
    {
        for (const auto& [childName, childEntry] : sdf.getChildren())
        {
            collectInputsPostOrder(*childEntry.first, outNumbers, outGradientHeaders, outGradientStops, outChildTransforms);
            outChildTransforms.push_back(glm::mat4(childEntry.second));
        }

        for (const auto& [numName, numVal] : sdf.getNumbers())
        {
            outNumbers.push_back(static_cast<float>(numVal));
        }

        for (const auto& [gradName, gradient] : sdf.getGradients())
        {
            const auto& stops   = gradient.getStops();
            uint32_t    offset  = static_cast<uint32_t>(outGradientStops.size());
            uint32_t    count   = static_cast<uint32_t>(stops.size());
            uint32_t    curveId = static_cast<uint32_t>(gradient.getInterpolation());
            outGradientHeaders.emplace_back(offset, count, curveId, 0u);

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
                outGradientStops.emplace_back(static_cast<float>(positions[s]), static_cast<float>(values[s]), tangentVal, 0.0f);
            }
        }
    }

    void SdfSlangBuilder::collectInputs(const CADacomb::Sdf&     sdf,
                                        std::vector<float>&      outNumbers,
                                        std::vector<glm::uvec4>& outGradientHeaders,
                                        std::vector<glm::vec4>&  outGradientStops,
                                        std::vector<glm::mat4>&  outChildTransforms)
    {
        outNumbers.clear();
        outGradientHeaders.clear();
        outGradientStops.clear();
        outChildTransforms.clear();

        collectInputsPostOrder(sdf, outNumbers, outGradientHeaders, outGradientStops, outChildTransforms);

        if (outNumbers.empty())
        {
            outNumbers.push_back(0.0f);
        }
        if (outGradientHeaders.empty())
        {
            outGradientHeaders.emplace_back(0u, 0u, 0u, 0u);
        }
        if (outGradientStops.empty())
        {
            outGradientStops.emplace_back(0.0f, 0.0f, 0.0f, 0.0f);
        }
        if (outChildTransforms.empty())
        {
            outChildTransforms.emplace_back(1.0f);
        }
    }
}
