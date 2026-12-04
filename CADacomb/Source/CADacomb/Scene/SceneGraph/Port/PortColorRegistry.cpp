#include "PortColorRegistry.h"

namespace CADacomb::SceneGraph
{
    PortColorRegistry::PortColorRegistry()
    {
        colors["Base"] = glm::u8vec4(0, 214, 163, 255);
    }

    PortColorRegistry::~PortColorRegistry() {}

    void PortColorRegistry::registerColor(const std::string& portType, const glm::u8vec4& color)
    {
        colors[portType] = color;
    }

    bool PortColorRegistry::hasColor(const std::string& portType) const
    {
        return colors.find(portType) != colors.end();
    }

    glm::u8vec4 PortColorRegistry::getColor(const std::string& portType) const
    {
        std::unordered_map<std::string, glm::u8vec4>::const_iterator it = colors.find(portType);
        if (it != colors.end())
        {
            return it->second;
        }
        return defaultColor;
    }

    const glm::u8vec4& PortColorRegistry::getDefaultColor() const
    {
        return defaultColor;
    }

    void PortColorRegistry::setDefaultColor(const glm::u8vec4& color)
    {
        defaultColor = color;
    }
}

#ifdef ISTESTPROJECT
#include <catch2/catch_test_macros.hpp>

TEST_CASE("PortColorRegistry/BlenderStandardDefaults")
{
    CADacomb::SceneGraph::PortColorRegistry registry;

    CHECK(registry.hasColor("Base"));
    CHECK(registry.getColor("Base") == glm::u8vec4(0, 214, 163, 255));
}

TEST_CASE("PortColorRegistry/OutsideRegistrationAndOverwrite")
{
    CADacomb::SceneGraph::PortColorRegistry registry;
    glm::u8vec4                             red(255, 0, 0, 255);
    glm::u8vec4                             green(0, 255, 0, 255);

    CHECK_FALSE(registry.hasColor("Hydraulic"));
    registry.registerColor("Hydraulic", red);
    CHECK(registry.hasColor("Hydraulic"));
    CHECK(registry.getColor("Hydraulic") == red);

    registry.registerColor("Hydraulic", green);
    CHECK(registry.getColor("Hydraulic") == green);
}

TEST_CASE("PortColorRegistry/UnknownTypeReturnsDefaultColor")
{
    CADacomb::SceneGraph::PortColorRegistry registry;

    CHECK(registry.getDefaultColor() == glm::u8vec4(128, 128, 128, 255));
    CHECK(registry.getColor("UnknownType") == glm::u8vec4(128, 128, 128, 255));

    glm::u8vec4 customDefault(255, 255, 0, 255);
    registry.setDefaultColor(customDefault);
    CHECK(registry.getDefaultColor() == customDefault);
    CHECK(registry.getColor("UnknownType") == customDefault);
}
#endif
