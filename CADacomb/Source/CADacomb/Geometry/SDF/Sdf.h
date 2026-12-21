#pragma once

#include "CADacomb/Math/Formula/Formula.h"
#include "CADacomb/Math/Interpolation/Gradient.h"
#include "CADacomb/Geometry/SDF/SdfCurveData.h"
#include "CADacomb/Core/Util/AABB3.h"

#include <cstddef>
#include <glm/glm.hpp>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>

namespace CADacomb
{
    // Signed Distance Field defined by a 3D-to-1D Formula, local AABB bounds, and optional named scalar, gradient, and child SDF inputs.
    class Sdf
    {
      public:
        Sdf();
        Sdf(const Formula& formula, const AABB3& aabb);
        Sdf(const std::string& expression, const AABB3& aabb);
        virtual ~Sdf();

        const Formula& getFormula() const;
        void           setFormula(const Formula& formula);

        const std::string& getExpression() const;
        void               setExpression(const std::string& expression);

        const AABB3& getAABB() const;
        void         setAABB(const AABB3& aabb);

        void addNumber(const std::string& rawName, double value);
        void addGradient(const std::string& rawName, const Interpolation::Gradient& gradient);
        void addChild(const std::string& rawName, const Sdf& child, const glm::dmat4& relInvTransform);

        bool                hasCurveData() const;
        const SdfCurveData& getCurveData() const;
        void                setCurveData(const SdfCurveData& data);
        void                clearCurveData();

        const std::map<std::string, double>&                                      getNumbers() const;
        const std::map<std::string, Interpolation::Gradient>&                     getGradients() const;
        const std::map<std::string, std::pair<std::shared_ptr<Sdf>, glm::dmat4>>& getChildren() const;

        Formula toStandaloneFormula() const;

        nlohmann::json toJson() const;
        static Sdf     fromJson(const nlohmann::json& json);

      private:
        static std::string sanitizeIdentifier(const std::string& rawName);
        std::string        makeUniqueIdentifier(const std::string& rawName) const;
        static std::string emitGradientFunction(const std::string& name, const Interpolation::Gradient& gradient);
        static std::string emitChildFunction(const std::string& name, const Sdf& child, const glm::dmat4& relInvTransform);

        Formula                                                            formula;
        AABB3                                                              aabb;
        std::map<std::string, double>                                      numbers;
        std::map<std::string, Interpolation::Gradient>                     gradients;
        std::map<std::string, std::pair<std::shared_ptr<Sdf>, glm::dmat4>> children;
        bool                                                               curveDataEnabled = false;
        SdfCurveData                                                       curveData;
    };
}
