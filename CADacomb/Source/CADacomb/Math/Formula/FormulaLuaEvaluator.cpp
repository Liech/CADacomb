#include "CADacomb/Math/Formula/FormulaLuaEvaluator.h"

#include "CADacomb/Math/Formula/FormulaLuaEmitter.h"
#include "CADacomb/Math/Formula/Formula.h"

#include <exception>

namespace CADacomb
{
    FormulaLuaEvaluator::FormulaLuaEvaluator() {}

    FormulaLuaEvaluator::~FormulaLuaEvaluator()
    {
        evalRow3DFunction    = Polyglot::Node();
        evalSingle3DFunction = Polyglot::Node();
        evalFunction         = Polyglot::Node();
        engine.reset();
    }

    bool FormulaLuaEvaluator::compile(const Formula& formula, std::string& outError)
    {
        compiled             = false;
        outputCount          = formula.getOutputCount();
        evalRow3DFunction    = Polyglot::Node();
        evalSingle3DFunction = Polyglot::Node();
        evalFunction         = Polyglot::Node();
        engine.reset();
        outError.clear();

        try
        {
            engine                = std::make_unique<Polyglot::Lua::LuaEngine>();
            std::string luaSource = FormulaLuaEmitter::emit(formula);
            engine->executeString(luaSource);
            evalFunction = engine->getVar(formula.getName());
            if (!evalFunction.isFunction())
            {
                outError = "Emitted Lua script did not define function: " + formula.getName();
                return false;
            }
            if (formula.getInputCount() == 3 && formula.getOutputCount() == 1)
            {
                evalSingle3DFunction = engine->getVar("__cadacomb_evalSingle3D");
                evalRow3DFunction    = engine->getVar("__cadacomb_evalRow3D");
            }
            compiled = true;
            return true;
        }
        catch (const std::exception& e)
        {
            outError = e.what();
            return false;
        }
    }

    std::vector<float> FormulaLuaEvaluator::evaluate(const std::vector<float>& input) const
    {
        std::vector<Polyglot::Node> inputNodes;
        inputNodes.reserve(input.size());
        for (size_t i = 0; i < input.size(); i++)
        {
            inputNodes.push_back(Polyglot::Node(static_cast<double>(input[i])));
        }

        Polyglot::Node fn         = evalFunction;
        Polyglot::Node resultNode = fn(Polyglot::Node(inputNodes));

        std::vector<float> result;
        result.reserve(outputCount);
        for (size_t i = 0; i < outputCount; i++)
        {
            result.push_back(static_cast<float>(resultNode[std::to_string(i + 1)].asDouble()));
        }
        return result;
    }

    double FormulaLuaEvaluator::evaluateSingle3D(double x, double y, double z) const
    {
        if (evalSingle3DFunction.isFunction())
        {
            Polyglot::Node fn = evalSingle3DFunction;
            Polyglot::Node args(std::vector<Polyglot::Node>{ Polyglot::Node(x), Polyglot::Node(y), Polyglot::Node(z) });
            return fn(args).asDouble();
        }
        std::vector<float> res = evaluate({ static_cast<float>(x), static_cast<float>(y), static_cast<float>(z) });
        return res.empty() ? 1.0 : static_cast<double>(res[0]);
    }

    void FormulaLuaEvaluator::evaluateRow3D(double x0, double dx, double y, double z, size_t count, double* outValues) const
    {
        if (count == 0)
        {
            return;
        }
        if (evalRow3DFunction.isFunction())
        {
            Polyglot::Node fn = evalRow3DFunction;
            Polyglot::Node args(std::vector<Polyglot::Node>{ Polyglot::Node(x0), Polyglot::Node(dx), Polyglot::Node(y), Polyglot::Node(z), Polyglot::Node(static_cast<double>(count)) });
            Polyglot::Node res = fn(args);
            for (size_t i = 0; i < count; i++)
            {
                outValues[i] = res[std::to_string(i + 1)].asDouble();
            }
            return;
        }
        for (size_t i = 0; i < count; i++)
        {
            outValues[i] = evaluateSingle3D(x0 + static_cast<double>(i) * dx, y, z);
        }
    }

    bool FormulaLuaEvaluator::isCompiled() const
    {
        return compiled;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("FormulaLuaEvaluator/MultilineWithHelperAndDifferentArities")
{
    CADacomb::Formula formula;
    formula.setName("sphereAndRadius");
    formula.setInputCount(4);
    formula.setOutputCount(2);
    formula.setHelper("float sdSphere(float3 p, float r)\n"
                      "{\n"
                      "    return length(p) - r;\n"
                      "}");
    formula.setExpression("float3 p = float3(input[0], input[1], input[2]);\n"
                          "float r = input[3];\n"
                          "output[0] = sdSphere(p, r);\n"
                          "output[1] = length(p);");

    CADacomb::FormulaLuaEvaluator evaluator;
    std::string                   error;
    REQUIRE(evaluator.compile(formula, error));
    CHECK(error.empty());

    std::vector<float> out = evaluator.evaluate({ 3.0f, 4.0f, 0.0f, 2.0f });
    REQUIRE(out.size() == 2);
    CHECK(out[0] == Catch::Approx(3.0f));
    CHECK(out[1] == Catch::Approx(5.0f));
}

TEST_CASE("FormulaLuaEvaluator/InvalidFormulaReportsError")
{
    CADacomb::Formula formula;
    formula.setName("broken");
    formula.setExpression("output[0] = (((bad syntax;");

    CADacomb::FormulaLuaEvaluator evaluator;
    std::string                   error;
    CHECK_FALSE(evaluator.compile(formula, error));
    CHECK_FALSE(error.empty());
    CHECK_FALSE(evaluator.isCompiled());
}
#endif
