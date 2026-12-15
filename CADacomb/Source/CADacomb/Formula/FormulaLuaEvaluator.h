#pragma once

#include "CADacomb/Formula/Formula.h"
#include "CADacomb/Formula/FormulaBindings.h"
#include "Polyglot/Lua/LuaEngine.h"
#include "Polyglot/Node.h"

#include <memory>
#include <string>
#include <vector>

namespace CADacomb
{
    // Compiles and evaluates a float-array Formula on the CPU using Polyglot's LuaEngine.
    class FormulaLuaEvaluator
    {
      public:
        FormulaLuaEvaluator();
        virtual ~FormulaLuaEvaluator();

        bool               compile(const Formula& formula, std::string& outError);
        bool               compile(const Formula& formula, const FormulaBindings& bindings, std::string& outError);
        std::vector<float> evaluate(const std::vector<float>& input) const;
        double             evaluateSingle3D(double x, double y, double z) const;
        void               evaluateRow3D(double x0, double dx, double y, double z, size_t count, double* outValues) const;
        bool               isCompiled() const;

      private:
        std::unique_ptr<Polyglot::Lua::LuaEngine> engine;
        Polyglot::Node                            evalFunction;
        Polyglot::Node                            evalSingle3DFunction;
        Polyglot::Node                            evalRow3DFunction;
        size_t                                    outputCount = 0;
        bool                                      compiled    = false;
    };
}
