#pragma once

#include "CADacomb/Core/Util/AABB3.h"
#include "CADacomb/Geometry/SDF/SdfCurveData.h"
#include "CADacomb/Math/Formula/Formula.h"
#include "CADacomb/Math/Interpolation/Gradient.h"

#include <cstddef>
#include <glm/glm.hpp>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>

namespace CADacomb
{
    // Signed Distance Field defined by a 3D-to-1D Formula, local AABB bounds, smoothness, and optional scalar, gradient, and CSG child SDF bins.
    class Sdf final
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

        double getSmoothness() const;
        void   setSmoothness(double smoothness);

        bool isEnabled() const;
        void setEnabled(bool enabled);

        void addNumber(const std::string& rawName, double value);
        void addGradient(const std::string& rawName, const Interpolation::Gradient& gradient);
        void addChild(const std::string& rawName, const Sdf& child, const glm::dmat4& relInvTransform);
        void subtractChild(const std::string& rawName, const Sdf& child, const glm::dmat4& relInvTransform);
        void intersectChild(const std::string& rawName, const Sdf& child, const glm::dmat4& relInvTransform);

        bool                hasCurveData() const;
        const SdfCurveData& getCurveData() const;
        void                setCurveData(const SdfCurveData& data);
        void                clearCurveData();

        const std::map<std::string, double>&                                      getNumbers() const;
        const std::map<std::string, Interpolation::Gradient>&                     getGradients() const;
        const std::map<std::string, std::pair<std::shared_ptr<Sdf>, glm::dmat4>>& getAddChildren() const;
        const std::map<std::string, std::pair<std::shared_ptr<Sdf>, glm::dmat4>>& getSubtractChildren() const;
        const std::map<std::string, std::pair<std::shared_ptr<Sdf>, glm::dmat4>>& getIntersectChildren() const;

        Formula toStandaloneFormula() const;

        nlohmann::json toJson() const;
        static Sdf     fromJson(const nlohmann::json& json);

      private:
        static std::string sanitizeIdentifier(const std::string& rawName);
        std::string        makeUniqueIdentifier(const std::string& rawName) const;
        static std::string emitGradientFunction(const std::string& name, const Interpolation::Gradient& gradient);
        static std::string emitCsgHelpers();
        static std::string emitChildBinCombineLines(const std::map<std::string, std::pair<std::shared_ptr<Sdf>, glm::dmat4>>& bin,
                                                    const char*                                                               fnName,
                                                    const std::string&                                                        distVar,
                                                    const std::string&                                                        posExpr,
                                                    const std::string&                                                        indent);
        static std::string emitChildFunction(const std::string& name, const Sdf& child, const glm::dmat4& relInvTransform);

        Formula                                                            formula;
        AABB3                                                              aabb;
        double                                                             smoothness = 0.0;
        bool                                                               enabled    = true;
        std::map<std::string, double>                                      numbers;
        std::map<std::string, Interpolation::Gradient>                     gradients;
        std::map<std::string, std::pair<std::shared_ptr<Sdf>, glm::dmat4>> addChildren;
        std::map<std::string, std::pair<std::shared_ptr<Sdf>, glm::dmat4>> subtractChildren;
        std::map<std::string, std::pair<std::shared_ptr<Sdf>, glm::dmat4>> intersectChildren;
        bool                                                               curveDataEnabled = false;
        SdfCurveData                                                       curveData;
    };
}
