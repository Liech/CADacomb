#include "CADacombRender/SDFRaycast/SdfRaycastRenderer.h"

#include "CADacomb/Math/Interpolation/CurveInterpolator.h"
#include "CADacombRender/Formula/FormulaSlangEmitter.h"
#include "Vulcant/Interface/Graphic/VulcantCullMode.h"
#include "Vulcant/Interface/Graphic/VulcantFrontFace.h"
#include "Vulcant/Interface/Graphic/VulcantGraphicCommand.h"
#include "Vulcant/Interface/Graphic/VulcantGraphicPipeline.h"
#include "Vulcant/Interface/Graphic/VulcantRasterizationConfig.h"
#include "Vulcant/Interface/Resource/VulcantBuffer.h"
#include "Vulcant/Interface/Resource/VulcantImage.h"
#include "Vulcant/Interface/Resource/VulcantResource.h"
#include "Vulcant/Interface/Resource/VulcantSet.h"
#include "Vulcant/Interface/VulcantDevice.h"
#include "Vulcant/Interface/VulcantShader.h"

#include <array>
#include <exception>
#include <sstream>
#include <vector>

namespace CADacomb::Render
{
    SdfRaycastRenderer::SdfRaycastRenderer(Vulcant::VulcantDevice& deviceInput)
      : device(deviceInput)
    {
        initializeResources();
    }

    SdfRaycastRenderer::~SdfRaycastRenderer()
    {
        if (drawCmd)
        {
            drawCmd->wait();
            drawCmd.reset();
        }
        descriptorSet.reset();
        pipeline.reset();
        childTransformsBuffer.reset();
        gradientStopsBuffer.reset();
        gradientHeadersBuffer.reset();
        numbersBuffer.reset();
        raycastParamsUbo.reset();
        sceneDataUbo.reset();
        indirectBuffer.reset();
        proxyVertexBuffer.reset();
        fragShader.reset();
        vertShader.reset();
    }

    std::string SdfRaycastRenderer::buildVertexShaderSource()
    {
        return R"SLANG(
struct SceneUniform
{
    float4x4 viewMatrix;
    float4x4 projectionMatrix;
    float4x4 invProjectionMatrix;
    float4x4 invViewMatrix;
    float4   cameraPos;
    float2   resolution;
    float    nearPlane;
    float    farPlane;
};

struct SdfRaycastParams
{
    float4x4 modelMatrix;
    float4x4 invModelMatrix;
    float4x4 normalMatrix;
    float4   aabbMin;
    float4   aabbSize;
    float4   baseColor;
    uint     maxSteps;
    float    hitEpsilon;
    float    stepScale;
    float    normalEpsilon;
    float    ambientStrength;
    float    pad0;
    float    pad1;
    float    pad2;
};

struct VertexInput
{
    float3 unitPosition : POSITION;
};

struct VertexOutput
{
    float4 position : SV_Position;
};

[[vk::binding(0, 0)]] ConstantBuffer<SceneUniform>     scene;
[[vk::binding(1, 0)]] ConstantBuffer<SdfRaycastParams> raycastParams;

[shader("vertex")]
VertexOutput main(VertexInput input)
{
    VertexOutput output;
    float3 localPos = raycastParams.aabbMin.xyz + input.unitPosition * raycastParams.aabbSize.xyz;
    float4 worldPos = mul(raycastParams.modelMatrix, float4(localPos, 1.0));
    float4 viewPos  = mul(scene.viewMatrix, worldPos);
    output.position = mul(scene.projectionMatrix, viewPos);
    return output;
}
)SLANG";
    }

    void SdfRaycastRenderer::emitSlangChildNode(std::ostringstream&  out,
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

    std::string SdfRaycastRenderer::emitSlangInputs(const CADacomb::Sdf& sdf)
    {
        std::ostringstream out;
        out << "[[vk::binding(2, 0)]] StructuredBuffer<float>    sdfNumbers;\n";
        out << "[[vk::binding(3, 0)]] StructuredBuffer<uint4>    sdfGradientHeaders;\n";
        out << "[[vk::binding(4, 0)]] StructuredBuffer<float4>   sdfGradientStops;\n";
        out << "[[vk::binding(5, 0)]] StructuredBuffer<float4x4> sdfChildTransforms;\n\n";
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

        return out.str();
    }

    std::string SdfRaycastRenderer::buildFragmentShaderSource(const CADacomb::Sdf& sdf)
    {
        std::ostringstream out;
        out << emitSlangInputs(sdf);
        out << FormulaSlangEmitter::emit(sdf.getFormula()) << "\n";
        for (const auto& [numName, numVal] : sdf.getNumbers())
        {
            out << "#undef " << numName << "\n";
        }
        out << R"SLANG(
struct SceneUniform
{
    float4x4 viewMatrix;
    float4x4 projectionMatrix;
    float4x4 invProjectionMatrix;
    float4x4 invViewMatrix;
    float4   cameraPos;
    float2   resolution;
    float    nearPlane;
    float    farPlane;
};

struct SdfRaycastParams
{
    float4x4 modelMatrix;
    float4x4 invModelMatrix;
    float4x4 normalMatrix;
    float4   aabbMin;
    float4   aabbSize;
    float4   baseColor;
    uint     maxSteps;
    float    hitEpsilon;
    float    stepScale;
    float    normalEpsilon;
    float    ambientStrength;
    float    pad0;
    float    pad1;
    float    pad2;
};

struct FragmentInput
{
    float4 position : SV_Position;
};

struct FragmentOutput
{
    float4 color  : SV_Target0;
    float4 normal : SV_Target1;
    float  depth  : SV_Depth;
};

[[vk::binding(0, 0)]] ConstantBuffer<SceneUniform>     scene;
[[vk::binding(1, 0)]] ConstantBuffer<SdfRaycastParams> raycastParams;

float sampleSdf(float3 p)
{
    float inp[3] = { p.x, p.y, p.z };
    float outp[1];
)SLANG";
        out << "    " << sdf.getFormula().getName() << "(inp, outp);\n";
        out << R"SLANG(    return outp[0] + (sdfNumbers[0] + float(sdfGradientHeaders[0].x) + sdfGradientStops[0].x + sdfChildTransforms[0][0][0]) * raycastParams.pad0;
}

float3 estimateNormal(float3 p, float eps)
{
    const float2 k = float2(1.0, -1.0);
    return normalize(
        k.xyy * sampleSdf(p + k.xyy * eps) +
        k.yyx * sampleSdf(p + k.yyx * eps) +
        k.yxy * sampleSdf(p + k.yxy * eps) +
        k.xxx * sampleSdf(p + k.xxx * eps));
}

bool intersectAABB(float3 ro, float3 rd, float3 bmin, float3 bmax, out float tNear, out float tFar)
{
    float3 invDir = 1.0 / rd;
    float3 t0 = (bmin - ro) * invDir;
    float3 t1 = (bmax - ro) * invDir;
    float3 tsmaller = min(t0, t1);
    float3 tbigger  = max(t0, t1);
    tNear = max(max(tsmaller.x, tsmaller.y), tsmaller.z);
    tFar  = min(min(tbigger.x, tbigger.y), tbigger.z);
    return tFar >= max(tNear, 0.0);
}

[shader("fragment")]
FragmentOutput main(FragmentInput input)
{
    float2 ndc = (input.position.xy / max(scene.resolution, float2(1.0))) * 2.0 - 1.0;

    float4 nearView = mul(scene.invProjectionMatrix, float4(ndc, 0.0, 1.0));
    nearView /= nearView.w;
    float4 farView = mul(scene.invProjectionMatrix, float4(ndc, 1.0, 1.0));
    farView /= farView.w;

    float3 worldOrigin = mul(scene.invViewMatrix, float4(nearView.xyz, 1.0)).xyz;
    float3 worldFar    = mul(scene.invViewMatrix, float4(farView.xyz, 1.0)).xyz;
    float3 worldDir    = normalize(worldFar - worldOrigin);

    float3 localOrigin = mul(raycastParams.invModelMatrix, float4(worldOrigin, 1.0)).xyz;
    float3 localFar    = mul(raycastParams.invModelMatrix, float4(worldOrigin + worldDir, 1.0)).xyz;
    float3 localDelta  = localFar - localOrigin;
    float  localPerW   = length(localDelta);
    float3 localDir    = localDelta / max(localPerW, 1e-6);

    float3 bmin = raycastParams.aabbMin.xyz;
    float3 bmax = bmin + raycastParams.aabbSize.xyz;

    float tNear;
    float tFar;
    if (!intersectAABB(localOrigin, localDir, bmin, bmax, tNear, tFar))
    {
        discard;
    }

    float projY        = max(abs(scene.projectionMatrix[1][1]), 1e-4);
    float resY         = max(scene.resolution.y, 1.0);
    float halfPixScale = (1.0 / (projY * resY)) * localPerW;
    bool  isOrtho      = (abs(scene.projectionMatrix[3][3] - 1.0) < 1e-4) && (abs(scene.projectionMatrix[2][3]) < 1e-4);

    float  t              = max(tNear, 0.0);
    bool   hit            = false;
    float3 hitLocal       = float3(0.0);
    float  hitEps         = raycastParams.hitEpsilon;
    float  omega          = 1.5;
    float  previousRadius = 0.0;
    float  stepLength     = 0.0;

    for (uint step = 0; step < raycastParams.maxSteps && t <= tFar; step++)
    {
        float3 p = localOrigin + localDir * t;
        float  d = sampleSdf(p);
        float  r = d * raycastParams.stepScale;

        if (stepLength > 0.0 && omega > 1.0 && (previousRadius + r) < stepLength)
        {
            t              = t - stepLength + previousRadius;
            previousRadius = 0.0;
            stepLength     = 0.0;
            omega          = 1.0;
            continue;
        }

        float eps = max(raycastParams.hitEpsilon, isOrtho ? halfPixScale : (t * halfPixScale));
        if (d <= eps)
        {
            hit      = true;
            hitLocal = p;
            hitEps   = eps;
            break;
        }

        previousRadius = max(r, eps);
        stepLength     = previousRadius * omega;
        if (omega > 1.0 && (t + stepLength) > tFar && (t + previousRadius) <= tFar)
        {
            stepLength = previousRadius;
            omega      = 1.0;
        }
        t += stepLength;
    }

    if (!hit)
    {
        discard;
    }

    float3 normalLocal = estimateNormal(hitLocal, max(raycastParams.normalEpsilon, hitEps * 0.5));
    float3 hitWorld    = mul(raycastParams.modelMatrix, float4(hitLocal, 1.0)).xyz;
    float3 normalWorld = normalize(mul((float3x3)raycastParams.normalMatrix, normalLocal));
    float3 normalView  = normalize(mul((float3x3)scene.viewMatrix, normalWorld));

    float3 lightDir = normalize(float3(0.4, 0.7, 0.6));
    float  ndotl    = max(dot(normalView, lightDir), 0.0);
    float  ambient  = clamp(raycastParams.ambientStrength, 0.0, 1.0);
    float3 color    = raycastParams.baseColor.rgb * (ambient + (1.0 - ambient) * ndotl);

    float4 clipPos = mul(scene.projectionMatrix, mul(scene.viewMatrix, float4(hitWorld, 1.0)));

    FragmentOutput output;
    output.color  = float4(color, 1.0);
    output.normal = float4(normalView * 0.5 + 0.5, 1.0);
    output.depth  = clipPos.z / clipPos.w;
    return output;
}
)SLANG";
        return out.str();
    }

    void SdfRaycastRenderer::initializeResources()
    {
        sceneDataUbo          = device.createUniform(1, sizeof(Vulcant::Toolkit::SceneData));
        raycastParamsUbo      = device.createUniform(1, sizeof(SdfRaycastParams));
        indirectBuffer        = device.createIndirectBuffer(1, sizeof(uint32_t) * 4);
        numbersBuffer         = device.createBuffer(1, sizeof(float), false);
        gradientHeadersBuffer = device.createBuffer(1, sizeof(glm::uvec4), false);
        gradientStopsBuffer   = device.createBuffer(1, sizeof(glm::vec4), false);
        childTransformsBuffer = device.createBuffer(1, sizeof(glm::mat4), false);
        numbersCapacity       = 1;
        gradientHeaderCap     = 1;
        gradientStopCap       = 1;
        childTransformCap     = 1;
        float      zero       = 0.0f;
        glm::uvec4 zeroHeader(0u, 0u, 0u, 0u);
        glm::vec4  zeroStop(0.0f, 0.0f, 0.0f, 0.0f);
        glm::mat4  identity(1.0f);
        numbersBuffer->uploadToGPU(&zero, 1, 0);
        gradientHeadersBuffer->uploadToGPU(&zeroHeader, 1, 0);
        gradientStopsBuffer->uploadToGPU(&zeroStop, 1, 0);
        childTransformsBuffer->uploadToGPU(&identity, 1, 0);

        const std::array<glm::vec3, 36> cubeVertices = {
            glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.0f, 0.0f), glm::vec3(1.0f, 1.0f, 0.0f), glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(1.0f, 1.0f, 0.0f), glm::vec3(1.0f, 0.0f, 0.0f),

            glm::vec3(0.0f, 0.0f, 1.0f), glm::vec3(1.0f, 1.0f, 1.0f), glm::vec3(0.0f, 1.0f, 1.0f), glm::vec3(0.0f, 0.0f, 1.0f), glm::vec3(1.0f, 0.0f, 1.0f), glm::vec3(1.0f, 1.0f, 1.0f),

            glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.0f, 1.0f), glm::vec3(0.0f, 1.0f, 1.0f), glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.0f, 1.0f), glm::vec3(0.0f, 1.0f, 0.0f),

            glm::vec3(1.0f, 0.0f, 0.0f), glm::vec3(1.0f, 1.0f, 1.0f), glm::vec3(1.0f, 0.0f, 1.0f), glm::vec3(1.0f, 0.0f, 0.0f), glm::vec3(1.0f, 1.0f, 0.0f), glm::vec3(1.0f, 1.0f, 1.0f),

            glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(1.0f, 0.0f, 1.0f), glm::vec3(0.0f, 0.0f, 1.0f), glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(1.0f, 0.0f, 0.0f), glm::vec3(1.0f, 0.0f, 1.0f),

            glm::vec3(0.0f, 1.0f, 0.0f), glm::vec3(0.0f, 1.0f, 1.0f), glm::vec3(1.0f, 1.0f, 1.0f), glm::vec3(0.0f, 1.0f, 0.0f), glm::vec3(1.0f, 1.0f, 1.0f), glm::vec3(1.0f, 1.0f, 0.0f)
        };

        proxyVertexBuffer = device.createVertexBuffer(cubeVertices.size(), sizeof(glm::vec3), false);
        proxyVertexBuffer->uploadToGPU(cubeVertices.data(), cubeVertices.size(), 0);

        uint32_t indirectCmd[4] = { 36u, 1u, 0u, 0u };
        indirectBuffer->uploadToGPU(indirectCmd, 1);

        vertShader = device.createSlangShader(buildVertexShaderSource());
        drawCmd    = device.createGraphicCommand();
    }

    void SdfRaycastRenderer::collectInputsPostOrder(const CADacomb::Sdf&     sdf,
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

    bool SdfRaycastRenderer::setSdf(const CADacomb::Sdf& sdf, std::string& outError)
    {
        outError.clear();
        std::string fragSource = buildFragmentShaderSource(sdf);
        if (fragSource == lastFragmentShaderSource)
        {
            if (!fragShader)
            {
                return false;
            }
            updateInputs(sdf);
            return true;
        }

        try
        {
            auto compiled = device.createSlangShader(fragSource);
            if (!compiled)
            {
                if (drawCmd)
                {
                    drawCmd->wait();
                }
                invalidatePipeline();
                fragShader.reset();
                lastFragmentShaderSource = std::move(fragSource);
                outError                 = "Failed to compile SDF Slang fragment shader.";
                return false;
            }

            if (drawCmd)
            {
                drawCmd->wait();
            }
            invalidatePipeline();
            fragShader               = std::move(compiled);
            lastFragmentShaderSource = std::move(fragSource);
            updateInputs(sdf);
            return true;
        }
        catch (const std::exception& e)
        {
            if (drawCmd)
            {
                drawCmd->wait();
            }
            invalidatePipeline();
            fragShader.reset();
            lastFragmentShaderSource = std::move(fragSource);
            outError                 = e.what();
            return false;
        }
    }

    void SdfRaycastRenderer::updateInputs(const CADacomb::Sdf& sdf)
    {
        std::vector<float>      numbers;
        std::vector<glm::uvec4> gradientHeaders;
        std::vector<glm::vec4>  gradientStops;
        std::vector<glm::mat4>  childTransforms;
        collectInputsPostOrder(sdf, numbers, gradientHeaders, gradientStops, childTransforms);

        if (numbers.empty())
        {
            numbers.push_back(0.0f);
        }
        if (gradientHeaders.empty())
        {
            gradientHeaders.emplace_back(0u, 0u, 0u, 0u);
        }
        if (gradientStops.empty())
        {
            gradientStops.emplace_back(0.0f, 0.0f, 0.0f, 0.0f);
        }
        if (childTransforms.empty())
        {
            childTransforms.emplace_back(1.0f);
        }

        bool bufferRecreated = false;
        if (numbers.size() != numbersCapacity || !numbersBuffer)
        {
            if (drawCmd)
            {
                drawCmd->wait();
            }
            numbersBuffer   = device.createBuffer(numbers.size(), sizeof(float), false);
            numbersCapacity = numbers.size();
            bufferRecreated = true;
        }
        if (gradientHeaders.size() != gradientHeaderCap || !gradientHeadersBuffer)
        {
            if (drawCmd)
            {
                drawCmd->wait();
            }
            gradientHeadersBuffer = device.createBuffer(gradientHeaders.size(), sizeof(glm::uvec4), false);
            gradientHeaderCap     = gradientHeaders.size();
            bufferRecreated       = true;
        }
        if (gradientStops.size() != gradientStopCap || !gradientStopsBuffer)
        {
            if (drawCmd)
            {
                drawCmd->wait();
            }
            gradientStopsBuffer = device.createBuffer(gradientStops.size(), sizeof(glm::vec4), false);
            gradientStopCap     = gradientStops.size();
            bufferRecreated     = true;
        }
        if (childTransforms.size() != childTransformCap || !childTransformsBuffer)
        {
            if (drawCmd)
            {
                drawCmd->wait();
            }
            childTransformsBuffer = device.createBuffer(childTransforms.size(), sizeof(glm::mat4), false);
            childTransformCap     = childTransforms.size();
            bufferRecreated       = true;
        }

        numbersBuffer->uploadToGPU(numbers.data(), numbers.size(), 0);
        gradientHeadersBuffer->uploadToGPU(gradientHeaders.data(), gradientHeaders.size(), 0);
        gradientStopsBuffer->uploadToGPU(gradientStops.data(), gradientStops.size(), 0);
        childTransformsBuffer->uploadToGPU(childTransforms.data(), childTransforms.size(), 0);

        if (bufferRecreated)
        {
            descriptorSet.reset();
        }
    }

    bool SdfRaycastRenderer::isReady() const
    {
        return vertShader != nullptr && fragShader != nullptr;
    }

    void SdfRaycastRenderer::invalidatePipeline()
    {
        descriptorSet.reset();
        pipeline.reset();
    }

    void SdfRaycastRenderer::ensurePipeline(Vulcant::VulcantImage& colorTarget, Vulcant::VulcantImage& normalTarget, Vulcant::VulcantImage& depthTarget)
    {
        if (!pipeline)
        {
            std::vector<Vulcant::VulcantShader*> shaders          = { fragShader.get(), vertShader.get() };
            std::vector<Vulcant::VulcantImage*>  colorAttachments = { &colorTarget, &normalTarget };

            Vulcant::VulcantRasterizationConfig rasterConfig;
            rasterConfig.setFrontFace(lastFlipWinding ? Vulcant::VulcantFrontFace::Clockwise : Vulcant::VulcantFrontFace::CounterClockwise);
            rasterConfig.setCullMode(Vulcant::VulcantCullMode::Front);
            rasterConfig.setClear(false);

            pipeline = device.createVulcanGraphicPipeline(shaders, colorAttachments, &depthTarget, nullptr, rasterConfig);
        }

        if (!descriptorSet)
        {
            std::vector<std::vector<std::shared_ptr<Vulcant::VulcantResource>>> sets;
            sets.push_back({ sceneDataUbo->asResource(),
                             raycastParamsUbo->asResource(),
                             numbersBuffer->asResource(),
                             gradientHeadersBuffer->asResource(),
                             gradientStopsBuffer->asResource(),
                             childTransformsBuffer->asResource() });
            descriptorSet = device.createSet(sets, *fragShader);
        }
    }

    void SdfRaycastRenderer::render(Vulcant::VulcantImage&             colorTarget,
                                    Vulcant::VulcantImage&             normalTarget,
                                    Vulcant::VulcantImage&             depthTarget,
                                    const Vulcant::Toolkit::SceneData& worldSceneData,
                                    const CADacomb::AABB3&             volumeBounds,
                                    const glm::dmat4&                  transformation,
                                    const glm::vec3&                   baseColor,
                                    uint32_t                           maxSteps,
                                    float                              hitEpsilon,
                                    float                              stepScale,
                                    float                              normalEpsilon,
                                    float                              ambientStrength)
    {
        if (!isReady())
        {
            return;
        }

        glm::ivec2 targetRes = colorTarget.getResolution();
        if (targetRes.x <= 0 || targetRes.y <= 0)
        {
            return;
        }

        bool flipWinding = (glm::determinant(glm::mat3(transformation)) * worldSceneData.projectionMatrix[1][1]) > 0.0f;
        if (targetRes != lastResolution || &colorTarget != lastColorTarget || flipWinding != lastFlipWinding)
        {
            lastResolution  = targetRes;
            lastColorTarget = &colorTarget;
            lastFlipWinding = flipWinding;
            invalidatePipeline();
            drawCmd = device.createGraphicCommand();
        }

        ensurePipeline(colorTarget, normalTarget, depthTarget);

        sceneDataUbo->uploadToGPU(&worldSceneData, 1);

        raycastParams.setTransformation(transformation);
        raycastParams.aabbMin         = glm::vec4(glm::vec3(volumeBounds.getMin()), 0.0f);
        raycastParams.aabbSize        = glm::vec4(glm::vec3(volumeBounds.getSize()), 0.0f);
        raycastParams.baseColor       = glm::vec4(baseColor, 1.0f);
        raycastParams.maxSteps        = maxSteps;
        raycastParams.hitEpsilon      = hitEpsilon;
        raycastParams.stepScale       = stepScale;
        raycastParams.normalEpsilon   = normalEpsilon;
        raycastParams.ambientStrength = ambientStrength;
        raycastParamsUbo->uploadToGPU(&raycastParams, 1);

        drawCmd->wait();
        drawCmd->startRecord();
        drawCmd->beginRendering(*pipeline);
        drawCmd->setViewportAndScissor(glm::uvec2(targetRes.x, targetRes.y));
        drawCmd->drawIndirect(*indirectBuffer, descriptorSet.get(), proxyVertexBuffer.get());
        drawCmd->endRendering();
        drawCmd->endRecord();
        drawCmd->runAsync();
        drawCmd->wait();
    }
}

#ifdef ISTESTPROJECT
#include "Vulcant/VulcantV/VulcantVDevice.h"
#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

namespace CADacomb::Render
{
    TEST_CASE("SdfRaycastRenderer/RendersSphereFromOutsideAndInsideAABB")
    {
        Vulcant::VulcantV::VulcantVDevice device({}, false);
        SdfRaycastRenderer                renderer(device);

        CADacomb::Sdf sdf;
        std::string   error;
        REQUIRE(renderer.setSdf(sdf, error));
        CHECK(error.empty());
        REQUIRE(renderer.isReady());

        constexpr uint32_t res = 32u;
        auto               colorTarget  = device.createImage(res, res, 1, Vulcant::VulcantImageFormat::R8G8B8A8_UNORM);
        auto               normalTarget = device.createImage(res, res, 1, Vulcant::VulcantImageFormat::R8G8B8A8_UNORM);
        auto               depthTarget  = device.createImage(res, res, 1, Vulcant::VulcantImageFormat::D32_SFLOAT);

        // Clear pipeline to initialize color, normal, and depth (depth = 1.0) before each render.
        auto clearVert = device.createSlangShader(R"SLANG(
[shader("vertex")]
float4 main(uint id : SV_VertexID) : SV_Position { return float4(0.0, 0.0, 0.0, 1.0); }
)SLANG");
        auto clearFrag = device.createSlangShader(R"SLANG(
struct Out { float4 c : SV_Target0; float4 n : SV_Target1; };
[shader("fragment")]
Out main() { Out o; o.c = float4(0.0); o.n = float4(0.0); return o; }
)SLANG");
        Vulcant::VulcantRasterizationConfig clearConfig;
        clearConfig.setClear(true);
        auto clearPipeline = device.createVulcanGraphicPipeline({ clearFrag.get(), clearVert.get() }, { colorTarget.get(), normalTarget.get() }, depthTarget.get(), nullptr, clearConfig);
        auto clearCmd      = device.createGraphicCommand();

        auto renderAndCheckCenter = [&](const glm::vec3& camPos, const glm::dmat4& modelMat, bool expectCornerMiss)
        {
            clearCmd->wait();
            clearCmd->startRecord();
            clearCmd->setClearColor(glm::vec4(0.0f, 0.0f, 0.0f, 0.0f));
            clearCmd->beginRendering(*clearPipeline);
            clearCmd->endRendering();
            clearCmd->endRecord();
            clearCmd->runAsync();
            clearCmd->wait();

            glm::mat4 view = glm::lookAt(camPos, glm::vec3(0.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.0f, 0.0f));
            glm::mat4 proj = glm::perspective(glm::radians(45.0f), 1.0f, 0.05f, 100.0f);
            proj[1][1] *= -1.0f;

            Vulcant::Toolkit::SceneData sceneData{};
            sceneData.viewMatrix          = view;
            sceneData.projectionMatrix    = proj;
            sceneData.invProjectionMatrix = glm::inverse(proj);
            sceneData.invViewMatrix       = glm::inverse(view);
            sceneData.cameraPos           = glm::vec4(camPos, 1.0f);
            sceneData.resolution          = glm::vec2(static_cast<float>(res), static_cast<float>(res));
            sceneData.nearPlane           = 0.05f;
            sceneData.farPlane            = 100.0f;

            renderer.render(*colorTarget, *normalTarget, *depthTarget, sceneData, sdf.getAABB(), modelMat, glm::vec3(0.8f, 0.8f, 0.8f));

            std::vector<uint8_t> pixels    = colorTarget->readPixelsRgba8();
            size_t               centerIdx = (static_cast<size_t>(res / 2u) * res + (res / 2u)) * 4u;
            CHECK(pixels[centerIdx + 3u] == 255u);
            CHECK(pixels[centerIdx + 0u] > 0u);
            if (expectCornerMiss)
            {
                CHECK(pixels[3u] == 0u);
            }
        };

        // Outside AABB
        renderAndCheckCenter(glm::vec3(0.0f, 0.0f, 3.0f), glm::dmat4(1.0), true);
        // Inside AABB (outside sphere)
        renderAndCheckCenter(glm::vec3(0.0f, 0.0f, 0.85f), glm::dmat4(1.0), false);
        // Mirrored transform (negative determinant)
        renderAndCheckCenter(glm::vec3(0.0f, 0.0f, 3.0f), glm::scale(glm::dmat4(1.0), glm::dvec3(-1.0, 1.0, 1.0)), true);
    }
}
#endif
