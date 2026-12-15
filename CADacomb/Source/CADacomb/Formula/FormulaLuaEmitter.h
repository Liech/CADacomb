#pragma once

#include "CADacomb/Formula/Formula.h"
#include "CADacomb/Formula/FormulaBindings.h"

#include <string>

namespace CADacomb
{
    // Emits a self-contained Lua snippet with a callable function generated from a Formula.
    class FormulaLuaEmitter
    {
      public:
        FormulaLuaEmitter();
        virtual ~FormulaLuaEmitter();

        static std::string emit(const Formula& formula);
        static std::string emit(const Formula& formula, const FormulaBindings& bindings);

      private:
        static std::string getMinimalPrelude();
        static std::string emitBindings(const FormulaBindings& bindings);
        static std::string trim(const std::string& text);
    };
}
