#pragma once

#include <string>

namespace CADacomb
{
    class Formula;
}

namespace CADacomb
{
    // Emits a self-contained Lua snippet with a callable function generated from a Formula.
    class FormulaLuaEmitter final
    {
      public:
        FormulaLuaEmitter();
        virtual ~FormulaLuaEmitter();

        static std::string emit(const Formula& formula);

      private:
        static std::string getMinimalPrelude();
        static std::string trim(const std::string& text);
    };
}
