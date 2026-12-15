#pragma once

#include "CADacomb/Interpolation/Gradient.h"

#include <cstddef>
#include <string>
#include <vector>

namespace CADacomb
{
    // Named scalar and 1D-gradient uniform bindings injected into Formula Slang and Lua evaluation.
    class FormulaBindings
    {
      public:
        static constexpr size_t GRADIENT_LUT_SIZE = 256;

        FormulaBindings();
        virtual ~FormulaBindings();

        void addNumber(const std::string& rawName, double value);
        void addGradient(const std::string& rawName, const Interpolation::Gradient& gradient);
        void addGradientSamples(const std::string& rawName, const std::vector<float>& samples);
        void clear();

        size_t             getNumberCount() const;
        const std::string& getNumberName(size_t index) const;
        double             getNumberValue(size_t index) const;

        size_t                    getGradientCount() const;
        const std::string&        getGradientName(size_t index) const;
        const std::vector<float>& getGradientSamples(size_t index) const;

        bool               isEmpty() const;
        std::string        getSignatureKey() const;
        std::vector<float> buildNumberBuffer() const;
        std::vector<float> buildGradientLutBuffer() const;

        static std::string        sanitizeIdentifier(const std::string& rawName);
        static std::vector<float> sampleGradient(const Interpolation::Gradient& gradient);

      private:
        std::string makeUniqueIdentifier(const std::string& rawName) const;

        std::vector<std::string>        numberNames;
        std::vector<double>             numberValues;
        std::vector<std::string>        gradientNames;
        std::vector<std::vector<float>> gradientLuts;
    };
}
