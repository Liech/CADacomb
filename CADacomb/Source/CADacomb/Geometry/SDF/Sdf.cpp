#include "CADacomb/Geometry/SDF/Sdf.h"

#include "CADacomb/Math/Interpolation/CurveInterpolator.h"

#include <cassert>
#include <cctype>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace CADacomb
{
    Sdf::Sdf()
      : aabb(glm::dvec3(-1.0), glm::dvec3(1.0))
    {
        formula.setName("sdfFormula");
        formula.setInputCount(3);
        formula.setOutputCount(1);
        formula.setExpression("float3 p = float3(input[0], input[1], input[2]);\noutput[0] = length(p) - 0.5;");
    }

    Sdf::Sdf(const Formula& formula, const AABB3& aabb)
      : formula(formula)
      , aabb(aabb)
    {
    }

    Sdf::Sdf(const std::string& expression, const AABB3& aabb)
      : aabb(aabb)
    {
        formula.setName("sdfFormula");
        formula.setInputCount(3);
        formula.setOutputCount(1);
        formula.setExpression(expression);
    }

    Sdf::~Sdf() {}

    const Formula& Sdf::getFormula() const
    {
        return formula;
    }

    void Sdf::setFormula(const Formula& newFormula)
    {
        formula = newFormula;
    }

    const std::string& Sdf::getExpression() const
    {
        return formula.getExpression();
    }

    void Sdf::setExpression(const std::string& expression)
    {
        formula.setExpression(expression);
    }

    const AABB3& Sdf::getAABB() const
    {
        return aabb;
    }

    void Sdf::setAABB(const AABB3& newAabb)
    {
        aabb = newAabb;
    }

    void Sdf::addNumber(const std::string& rawName, double value)
    {
        numbers.emplace(makeUniqueIdentifier(rawName), value);
    }

    void Sdf::addGradient(const std::string& rawName, const Interpolation::Gradient& gradient)
    {
        gradients.emplace(makeUniqueIdentifier(rawName), gradient);
    }

    void Sdf::addChild(const std::string& rawName, const Sdf& child, const glm::dmat4& relInvTransform)
    {
        children.emplace(makeUniqueIdentifier(rawName), std::make_pair(std::make_shared<Sdf>(child), relInvTransform));
    }

    const std::map<std::string, double>& Sdf::getNumbers() const
    {
        return numbers;
    }

    const std::map<std::string, Interpolation::Gradient>& Sdf::getGradients() const
    {
        return gradients;
    }

    const std::map<std::string, std::pair<std::shared_ptr<Sdf>, glm::dmat4>>& Sdf::getChildren() const
    {
        return children;
    }

    bool Sdf::hasCurveData() const
    {
        return curveDataEnabled;
    }

    const SdfCurveData& Sdf::getCurveData() const
    {
        return curveData;
    }

    void Sdf::setCurveData(const SdfCurveData& data)
    {
        curveData        = data;
        curveDataEnabled = true;
    }

    void Sdf::clearCurveData()
    {
        curveData        = SdfCurveData();
        curveDataEnabled = false;
    }

    std::string Sdf::emitGradientFunction(const std::string& name, const Interpolation::Gradient& gradient)
    {
        std::ostringstream out;
        out << std::fixed << std::setprecision(7);

        const auto& stops = gradient.getStops();
        out << "float " << name << "(float t)\n{\n";
        if (stops.empty())
        {
            out << "    return 0.0;\n}\n";
            return out.str();
        }
        if (stops.size() == 1)
        {
            out << "    return " << stops[0].getValue() << ";\n}\n";
            return out.str();
        }

        out << "    if (t <= " << stops.front().getPosition() << ")\n    {\n        return " << stops.front().getValue() << ";\n    }\n";
        out << "    if (t >= " << stops.back().getPosition() << ")\n    {\n        return " << stops.back().getValue() << ";\n    }\n";

        Interpolation::InterpolationCurve curve = gradient.getInterpolation();
        std::vector<double>               positions;
        std::vector<double>               values;
        positions.reserve(stops.size());
        values.reserve(stops.size());
        for (const auto& stop : stops)
        {
            positions.push_back(stop.getPosition());
            values.push_back(stop.getValue());
        }

        for (size_t i = 0; i + 1 < stops.size(); i++)
        {
            double x0   = positions[i];
            double x1   = positions[i + 1];
            double y0   = values[i];
            double y1   = values[i + 1];
            double span = x1 - x0;

            bool        isLast = (i + 2 == stops.size());
            std::string indent = isLast ? "    " : "        ";
            if (!isLast)
            {
                out << "    if (t < " << x1 << ")\n    {\n";
            }

            if (curve == Interpolation::InterpolationCurve::Step)
            {
                out << indent << "return " << y0 << ";\n";
            }
            else if (curve == Interpolation::InterpolationCurve::MonotoneCubic || curve == Interpolation::InterpolationCurve::CatmullRom)
            {
                double m0 = Interpolation::CurveInterpolator::tangent(positions, values, i, curve);
                double m1 = Interpolation::CurveInterpolator::tangent(positions, values, i + 1, curve);
                out << indent << "float s = (t - " << x0 << ") / " << span << ";\n";
                out << indent << "float s2 = s * s;\n";
                out << indent << "float s3 = s2 * s;\n";
                out << indent << "return (2.0 * s3 - 3.0 * s2 + 1.0) * " << y0 << " + (s3 - 2.0 * s2 + s) * " << (span * m0) << " + (-2.0 * s3 + 3.0 * s2) * " << y1 << " + (s3 - s2) * " << (span * m1)
                    << ";\n";
            }
            else
            {
                out << indent << "float s = (t - " << x0 << ") / " << span << ";\n";
                if (curve == Interpolation::InterpolationCurve::Smoothstep)
                {
                    out << indent << "float e = s * s * (3.0 - 2.0 * s);\n";
                }
                else if (curve == Interpolation::InterpolationCurve::Smootherstep)
                {
                    out << indent << "float e = s * s * s * (s * (s * 6.0 - 15.0) + 10.0);\n";
                }
                else if (curve == Interpolation::InterpolationCurve::EaseIn)
                {
                    out << indent << "float e = s * s * s;\n";
                }
                else if (curve == Interpolation::InterpolationCurve::EaseOut)
                {
                    out << indent << "float o = 1.0 - s;\n";
                    out << indent << "float e = 1.0 - o * o * o;\n";
                }
                else if (curve == Interpolation::InterpolationCurve::EaseInOut)
                {
                    out << indent << "float r = -2.0 * s + 2.0;\n";
                    out << indent << "float e = s < 0.5 ? 4.0 * s * s * s : 1.0 - r * r * r * 0.5;\n";
                }
                else
                {
                    out << indent << "float e = s;\n";
                }
                out << indent << "return lerp(" << y0 << ", " << y1 << ", e);\n";
            }

            if (!isLast)
            {
                out << "    }\n";
            }
        }
        out << "}\n";
        return out.str();
    }

    std::string Sdf::emitChildFunction(const std::string& name, const Sdf& child, const glm::dmat4& relInvTransform)
    {
        std::ostringstream out;
        out << std::fixed << std::setprecision(7);

        for (const auto& [childName, childEntry] : child.children)
        {
            out << emitChildFunction(childName, *childEntry.first, childEntry.second) << "\n";
        }
        for (const auto& [gradName, grad] : child.gradients)
        {
            out << emitGradientFunction(gradName, grad) << "\n";
        }
        Formula effectiveFormula = child.curveDataEnabled ? child.curveData.emitStandaloneFormula(child.formula.getName(), name) : child.formula;
        if (!effectiveFormula.getHelper().empty())
        {
            out << effectiveFormula.getHelper() << "\n";
        }

        auto replaceAll = [](std::string text, const std::string& from, const std::string& to) -> std::string
        {
            size_t pos = 0;
            while ((pos = text.find(from, pos)) != std::string::npos)
            {
                text.replace(pos, from.size(), to);
                pos += to.size();
            }
            return text;
        };

        std::string expr = effectiveFormula.getExpression();
        expr             = replaceAll(expr, "input[0]", "_pChild.x");
        expr             = replaceAll(expr, "input[1]", "_pChild.y");
        expr             = replaceAll(expr, "input[2]", "_pChild.z");
        expr             = replaceAll(expr, "output[0]", "_childOut");

        out << "float " << name << "(float3 _pParent)\n{\n";
        for (const auto& [numName, numVal] : child.numbers)
        {
            out << "    float " << numName << " = " << numVal << ";\n";
        }
        out << "    float3 _pChild = float3(\n";
        out << "        " << relInvTransform[0][0] << " * _pParent.x + " << relInvTransform[1][0] << " * _pParent.y + " << relInvTransform[2][0] << " * _pParent.z + " << relInvTransform[3][0]
            << ",\n";
        out << "        " << relInvTransform[0][1] << " * _pParent.x + " << relInvTransform[1][1] << " * _pParent.y + " << relInvTransform[2][1] << " * _pParent.z + " << relInvTransform[3][1]
            << ",\n";
        out << "        " << relInvTransform[0][2] << " * _pParent.x + " << relInvTransform[1][2] << " * _pParent.y + " << relInvTransform[2][2] << " * _pParent.z + " << relInvTransform[3][2]
            << ");\n";
        out << "    float _childOut = 0.0;\n";
        std::istringstream exprStream(expr);
        std::string        line;
        while (std::getline(exprStream, line))
        {
            out << "    " << line << "\n";
        }
        out << "    return _childOut;\n";
        out << "}\n";
        return out.str();
    }

    Formula Sdf::toStandaloneFormula() const
    {
        Formula baseFormula = curveDataEnabled ? curveData.emitStandaloneFormula(formula.getName(), "root") : formula;
        if (numbers.empty() && gradients.empty() && children.empty())
        {
            return baseFormula;
        }

        std::ostringstream out;
        out << std::fixed << std::setprecision(7);

        for (const auto& [numName, numVal] : numbers)
        {
            out << "static const float " << numName << " = " << numVal << ";\n";
        }

        for (const auto& [gradName, grad] : gradients)
        {
            out << "\n" << emitGradientFunction(gradName, grad);
        }

        for (const auto& [childName, childEntry] : children)
        {
            out << "\n" << emitChildFunction(childName, *childEntry.first, childEntry.second);
        }

        if (!baseFormula.getHelper().empty())
        {
            out << "\n" << baseFormula.getHelper();
        }

        Formula standalone = baseFormula;
        standalone.setHelper(out.str());
        return standalone;
    }

    std::string Sdf::sanitizeIdentifier(const std::string& rawName)
    {
        std::string out;
        out.reserve(rawName.size() + 1);
        for (size_t i = 0; i < rawName.size(); i++)
        {
            unsigned char ch = static_cast<unsigned char>(rawName[i]);
            if (std::isalnum(ch) || ch == '_')
            {
                out.push_back(static_cast<char>(ch));
            }
            else
            {
                out.push_back('_');
            }
        }
        if (out.empty())
        {
            return "unnamed";
        }
        if (std::isdigit(static_cast<unsigned char>(out[0])))
        {
            out.insert(out.begin(), '_');
        }
        return out;
    }

    std::string Sdf::makeUniqueIdentifier(const std::string& rawName) const
    {
        std::string base      = sanitizeIdentifier(rawName);
        std::string candidate = base;
        size_t      suffix    = 2;

        while (numbers.count(candidate) > 0 || gradients.count(candidate) > 0 || children.count(candidate) > 0)
        {
            candidate = base + "_" + std::to_string(suffix);
            suffix++;
        }
        return candidate;
    }

    nlohmann::json Sdf::toJson() const
    {
        nlohmann::json json;
        json["Version"]   = 1;
        json["Formula"]   = formula.toJson();
        json["BoundsMin"] = { aabb.getMin().x, aabb.getMin().y, aabb.getMin().z };
        json["BoundsMax"] = { aabb.getMax().x, aabb.getMax().y, aabb.getMax().z };
        return json;
    }

    Sdf Sdf::fromJson(const nlohmann::json& json)
    {
        assert(json.at("Version").get<int>() == 1);

        Formula               parsedFormula = Formula::fromJson(json.at("Formula"));
        const nlohmann::json& minJson       = json.at("BoundsMin");
        const nlohmann::json& maxJson       = json.at("BoundsMax");
        AABB3                 parsedBounds(glm::dvec3(minJson.at(0).get<double>(), minJson.at(1).get<double>(), minJson.at(2).get<double>()),
                                           glm::dvec3(maxJson.at(0).get<double>(), maxJson.at(1).get<double>(), maxJson.at(2).get<double>()));
        return Sdf(parsedFormula, parsedBounds);
    }
}

#ifdef ISTESTPROJECT
#include "CADacomb/Math/Formula/FormulaLuaEvaluator.h"

#include <cassert>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <glm/gtc/matrix_transform.hpp>

TEST_CASE("Sdf/JsonRoundTrip")
{
    CADacomb::Sdf  sdf("output[0] = length(float3(input[0], input[1], input[2])) - 0.75;", CADacomb::AABB3(glm::dvec3(-2.0), glm::dvec3(2.0)));
    nlohmann::json json   = sdf.toJson();
    CADacomb::Sdf  loaded = CADacomb::Sdf::fromJson(json);

    CHECK(json.at("Version").get<int>() == 1);
    CHECK(loaded.getExpression() == sdf.getExpression());
    CHECK(loaded.getAABB().getMin().x == Catch::Approx(-2.0));
    CHECK(loaded.getAABB().getMax().z == Catch::Approx(2.0));
}

TEST_CASE("Sdf/StandaloneFormulaEvaluatesNumbersExactGradientsAndChildren")
{
    CADacomb::Interpolation::Gradient stepGrad;
    stepGrad.setInterpolation(CADacomb::Interpolation::InterpolationCurve::Step);
    stepGrad.addStop(-2.0, 0.2);
    stepGrad.addStop(0.5, 0.6);
    stepGrad.addStop(2.0, 1.0);

    CADacomb::Interpolation::Gradient cubicGrad;
    cubicGrad.setInterpolation(CADacomb::Interpolation::InterpolationCurve::MonotoneCubic);
    cubicGrad.addStop(0.0, 0.1);
    cubicGrad.addStop(0.5, 0.8);
    cubicGrad.addStop(1.0, 0.3);

    CADacomb::Sdf childA("float3 p = float3(input[0], input[1], input[2]);\noutput[0] = length(p) - Radius;", CADacomb::AABB3(glm::dvec3(-1.0), glm::dvec3(1.0)));
    childA.addNumber("Radius", 0.5);

    CADacomb::Sdf childB("float3 p = float3(input[0], input[1], input[2]);\noutput[0] = length(p) - Radius;", CADacomb::AABB3(glm::dvec3(-1.0), glm::dvec3(1.0)));
    childB.addNumber("Radius", 0.25);

    CADacomb::Sdf parent("float3 p = float3(input[0], input[1], input[2]);\noutput[0] = min(Sphere_A(p), Sphere_B(p)) + stepProf(p.y) * 0.0 + cubicProf(0.25) - cubicProf(0.25);",
                         CADacomb::AABB3(glm::dvec3(-3.0), glm::dvec3(3.0)));
    parent.addGradient("stepProf", stepGrad);
    parent.addGradient("cubicProf", cubicGrad);
    parent.addChild("Sphere A", childA, glm::dmat4(1.0));
    parent.addChild("Sphere B", childB, glm::translate(glm::dmat4(1.0), glm::dvec3(-2.0, 0.0, 0.0)));

    CADacomb::FormulaLuaEvaluator evaluator;
    std::string                   err;
    REQUIRE(evaluator.compile(parent.toStandaloneFormula(), err));
    CHECK(evaluator.evaluateSingle3D(0.0, 0.0, 0.0) == Catch::Approx(-0.5));
    CHECK(evaluator.evaluateSingle3D(2.0, 0.0, 0.0) == Catch::Approx(-0.25));
    CHECK(evaluator.evaluateSingle3D(1.0, 0.0, 0.0) == Catch::Approx(0.5));

    CADacomb::Sdf gradCheck("output[0] = stepProf(input[0]) + cubicProf(input[1]);", CADacomb::AABB3(glm::dvec3(-2.0), glm::dvec3(2.0)));
    gradCheck.addGradient("stepProf", stepGrad);
    gradCheck.addGradient("cubicProf", cubicGrad);
    REQUIRE(evaluator.compile(gradCheck.toStandaloneFormula(), err));
    CHECK(evaluator.evaluateSingle3D(0.49, 0.25, 0.0) == Catch::Approx(stepGrad.evaluate(0.49) + cubicGrad.evaluate(0.25)).margin(1e-5));
    CHECK(evaluator.evaluateSingle3D(0.51, 0.75, 0.0) == Catch::Approx(stepGrad.evaluate(0.51) + cubicGrad.evaluate(0.75)).margin(1e-5));
}
#endif
