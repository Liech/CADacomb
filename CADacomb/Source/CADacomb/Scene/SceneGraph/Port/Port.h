#pragma once

#include "CADacomb/Scene/SceneGraph/Port/PortGender.h"
#include "CADacomb/Util/GUID.h"

#include <cstddef>
#include <glm/glm.hpp>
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

        virtual std::string getType() const           = 0;
        virtual size_t      getDimensionCount() const = 0;
        virtual PortGender  getGender() const         = 0;
        virtual size_t      getMaxAttachments() const = 0;
        virtual size_t      getMaxLinks() const       = 0;

        virtual glm::dmat4 evaluate(const std::vector<double>& parameters) const = 0;

        bool isCompatibleWith(const Port& other) const;

        const GUID&        getId() const;
        const std::string& getName() const;
        void               setName(const std::string& name);

      private:
        GUID        id;
        std::string name;
    };
}
