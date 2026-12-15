#include "CADacomb/Formula/FormulaBindings.h"

#include <algorithm>
#include <cctype>
#include <sstream>

namespace CADacomb
{
    FormulaBindings::FormulaBindings() {}

    FormulaBindings::~FormulaBindings() {}

    void FormulaBindings::addNumber(const std::string& rawName, double value)
    {
        numberNames.push_back(makeUniqueIdentifier(rawName));
        numberValues.push_back(value);
    }

    void FormulaBindings::addGradient(const std::string& rawName, const Interpolation::Gradient& gradient)
    {
        addGradientSamples(rawName, sampleGradient(gradient));
    }

    void FormulaBindings::addGradientSamples(const std::string& rawName, const std::vector<float>& samples)
    {
        std::vector<float> normalized(GRADIENT_LUT_SIZE, 0.0f);
        if (!samples.empty())
        {
            if (samples.size() == GRADIENT_LUT_SIZE)
            {
                normalized = samples;
            }
            else
            {
                for (size_t i = 0; i < GRADIENT_LUT_SIZE; i++)
                {
                    double t      = static_cast<double>(i) / static_cast<double>(GRADIENT_LUT_SIZE - 1);
                    double pos    = t * static_cast<double>(samples.size() - 1);
                    size_t lo     = static_cast<size_t>(pos);
                    size_t hi     = std::min(lo + 1, samples.size() - 1);
                    float  f      = static_cast<float>(pos - static_cast<double>(lo));
                    normalized[i] = samples[lo] + (samples[hi] - samples[lo]) * f;
                }
            }
        }

        gradientNames.push_back(makeUniqueIdentifier(rawName));
        gradientLuts.push_back(std::move(normalized));
    }

    void FormulaBindings::clear()
    {
        numberNames.clear();
        numberValues.clear();
        gradientNames.clear();
        gradientLuts.clear();
    }

    size_t FormulaBindings::getNumberCount() const
    {
        return numberNames.size();
    }

    const std::string& FormulaBindings::getNumberName(size_t index) const
    {
        return numberNames[index];
    }

    double FormulaBindings::getNumberValue(size_t index) const
    {
        return numberValues[index];
    }

    size_t FormulaBindings::getGradientCount() const
    {
        return gradientNames.size();
    }

    const std::string& FormulaBindings::getGradientName(size_t index) const
    {
        return gradientNames[index];
    }

    const std::vector<float>& FormulaBindings::getGradientSamples(size_t index) const
    {
        return gradientLuts[index];
    }

    bool FormulaBindings::isEmpty() const
    {
        return numberNames.empty() && gradientNames.empty();
    }

    std::string FormulaBindings::getSignatureKey() const
    {
        std::ostringstream out;
        out << "N:";
        for (size_t i = 0; i < numberNames.size(); i++)
        {
            out << numberNames[i] << ";";
        }
        out << "G:";
        for (size_t i = 0; i < gradientNames.size(); i++)
        {
            out << gradientNames[i] << ";";
        }
        return out.str();
    }

    std::vector<float> FormulaBindings::buildNumberBuffer() const
    {
        if (numberValues.empty())
        {
            return { 0.0f };
        }
        std::vector<float> result;
        result.reserve(numberValues.size());
        for (size_t i = 0; i < numberValues.size(); i++)
        {
            result.push_back(static_cast<float>(numberValues[i]));
        }
        return result;
    }

    std::vector<float> FormulaBindings::buildGradientLutBuffer() const
    {
        if (gradientLuts.empty())
        {
            return { 0.0f };
        }
        std::vector<float> result;
        result.reserve(gradientLuts.size() * GRADIENT_LUT_SIZE);
        for (size_t i = 0; i < gradientLuts.size(); i++)
        {
            result.insert(result.end(), gradientLuts[i].begin(), gradientLuts[i].end());
        }
        return result;
    }

    std::string FormulaBindings::sanitizeIdentifier(const std::string& rawName)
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

    std::vector<float> FormulaBindings::sampleGradient(const Interpolation::Gradient& gradient)
    {
        std::vector<float> samples(GRADIENT_LUT_SIZE, 0.0f);
        for (size_t i = 0; i < GRADIENT_LUT_SIZE; i++)
        {
            double t   = static_cast<double>(i) / static_cast<double>(GRADIENT_LUT_SIZE - 1);
            samples[i] = static_cast<float>(gradient.evaluate(t));
        }
        return samples;
    }

    std::string FormulaBindings::makeUniqueIdentifier(const std::string& rawName) const
    {
        std::string base      = sanitizeIdentifier(rawName);
        std::string candidate = base;
        size_t      suffix    = 2;

        auto exists = [&](const std::string& name) -> bool
        {
            for (size_t i = 0; i < numberNames.size(); i++)
            {
                if (numberNames[i] == name)
                {
                    return true;
                }
            }
            for (size_t i = 0; i < gradientNames.size(); i++)
            {
                if (gradientNames[i] == name)
                {
                    return true;
                }
            }
            return false;
        };

        while (exists(candidate))
        {
            candidate = base + "_" + std::to_string(suffix);
            suffix++;
        }
        return candidate;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

TEST_CASE("FormulaBindings/SanitizesAndDeduplicatesIdentifiers")
{
    CADacomb::FormulaBindings bindings;
    bindings.addNumber("My Radius", 1.5);
    bindings.addNumber("My Radius", 2.5);
    bindings.addNumber("123Scale", 3.0);

    CADacomb::Interpolation::Gradient grad;
    grad.addStop(0.0, 0.2);
    grad.addStop(1.0, 0.8);
    bindings.addGradient("Profile-Curve", grad);

    REQUIRE(bindings.getNumberCount() == 3);
    CHECK(bindings.getNumberName(0) == "My_Radius");
    CHECK(bindings.getNumberName(1) == "My_Radius_2");
    CHECK(bindings.getNumberName(2) == "_123Scale");
    REQUIRE(bindings.getGradientCount() == 1);
    CHECK(bindings.getGradientName(0) == "Profile_Curve");
    CHECK(bindings.buildGradientLutBuffer().size() == CADacomb::FormulaBindings::GRADIENT_LUT_SIZE);
    CHECK(bindings.getGradientSamples(0).front() == Catch::Approx(0.2f));
    CHECK(bindings.getGradientSamples(0).back() == Catch::Approx(0.8f));
}
#endif
