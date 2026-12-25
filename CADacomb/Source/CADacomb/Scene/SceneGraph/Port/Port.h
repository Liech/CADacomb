#pragma once

#include "CADacomb/Scene/SceneGraph/Port/PortGender.h"
#include "CADacomb/Core/Util/GUID.h"

#include <cstddef>
#include <glm/glm.hpp>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace CADacomb::SceneGraph
{
    // Abstract connector interface on a SceneNode; compatible ports mate by matching type and complementary gender.
    class Port
    {
      public:
        Port();
        virtual ~Port();

        virtual std::string getClassName() const      = 0;
        virtual std::string getType() const           = 0;
        virtual size_t      getDimensionCount() const = 0;
        virtual PortGender  getGender() const         = 0;
        virtual size_t      getMaxAttachments() const = 0;
        virtual size_t      getMaxLinks() const       = 0;
        virtual size_t      getMaxConnections() const;
        virtual bool        isRoadblock() const = 0;

        virtual std::vector<double> getDefaultParameters() const;
        virtual glm::dmat4          portToMatrix(const std::vector<double>& parameters) const = 0;
        virtual std::vector<double> matrixToPort(const glm::dmat4& matrix) const;

        virtual bool isCompatibleWith(const Port& other) const;

        virtual nlohmann::json toJson() const;
        virtual void           fromJson(const nlohmann::json& json);

        void               setId(const GUID& id);
        const GUID&        getId() const;
        const std::string& getName() const;
        void               setName(const std::string& name);

      private:
        GUID        id;
        std::string name;
    };
}
