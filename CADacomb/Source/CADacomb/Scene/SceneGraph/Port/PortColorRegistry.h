#pragma once

#include <glm/glm.hpp>
#include <string>
#include <unordered_map>

namespace CADacomb::SceneGraph
{
    // Registry mapping port type identifiers to RGBA8 display colors following Blender's socket color standard (Base = Geometry Teal).
    class PortColorRegistry final
    {
      public:
        PortColorRegistry();
        virtual ~PortColorRegistry();

        void        registerColor(const std::string& portType, const glm::u8vec4& color);
        bool        hasColor(const std::string& portType) const;
        glm::u8vec4 getColor(const std::string& portType) const;

        const glm::u8vec4& getDefaultColor() const;
        void               setDefaultColor(const glm::u8vec4& color);

      private:
        std::unordered_map<std::string, glm::u8vec4> colors;
        glm::u8vec4                                  defaultColor = glm::u8vec4(128, 128, 128, 255);
    };
}
